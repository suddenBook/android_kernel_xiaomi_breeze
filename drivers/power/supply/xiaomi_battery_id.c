// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPDX-FileCopyrightText: The LineageOS Project
 *
 * Tells the fuel gauge who has made the battery of a Xiaomi phone
 *
 * The fuel gauge runs in a subsystem and has a profile for each battery maker.
 * The maker stands in a DS28E30, an authentication chip with a single wire that
 * sits in the battery pack. The bootloader passes it on in shared memory if it
 * can read the chip, and leaves it to Linux if it can't. The subsystem looks
 * there only once, when it starts, so this driver has to be loaded before.
 *
 * It reads nothing but the page with the maker. No limit of the subsystem
 * depends on whether the battery is genuine.
 */

#include <linux/bits.h>
#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/irqflags.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/smem.h>

/*
 * Shared memory of bootloader, Linux and the subsystem, and the byte in it. As
 * in Xiaomi's driver, both flags only say that the maker is known.
 */
#define SMEM_CHARGER_BATTERY_INFO	81
#define BATTERY_ID_OFFSET		0x20
#define BATTERY_ID_VERIFIED		BIT(5)
#define BATTERY_ID_CHIP_OK		BIT(4)
#define BATTERY_ID_MAKER		GENMASK(3, 0)
#define BATTERY_ID_NVT			0
#define BATTERY_ID_SCUD			1

/*
 * The only commands this driver may send. After DS28E30_START others write to
 * the chip or disable it for good.
 */
#define ONE_WIRE_SKIP_ROM		0xcc
#define DS28E30_START			0x66
#define DS28E30_READ_MEMORY		0x44
#define DS28E30_RELEASE			0xaa

#define DS28E30_SUCCESS			0xaa
#define DS28E30_PAGE_SIZE		32
#define DS28E30_CRC_SIZE		2
/* What crc16() returns for data that is followed by its inverted checksum */
#define DS28E30_CRC_OK			0xb001

#define BATTERY_ID_PAUSE_MS		20

/*
 * How long to wait for the page, for which the chip needs up to 5 ms, and how
 * much later than at once to look at a bit that it sends. Xiaomi's driver does
 * what the second and the last attempt do.
 */
static const struct {
	unsigned int wait_ms;
	unsigned int sample_ns;
} battery_id_attempts[] = {
	{ 20, 0 }, { 100, 0 }, { 100, 300 }, { 100, 600 }, { 100, 0 }
};

/*
 * Bits at the overdrive speed of the 1-Wire bus. Each starts with a falling
 * edge, and how long the line stays low is what counts, so nothing may come in
 * between. The time after that has no upper limit.
 */
static bool ds28e30_reset(struct gpio_desc *line)
{
	unsigned long flags;
	bool present;

	local_irq_save(flags);
	gpiod_set_value(line, 0);
	udelay(48);
	gpiod_set_value(line, 1);
	udelay(7);
	present = !gpiod_get_value(line);
	local_irq_restore(flags);
	udelay(50);

	return present;
}

static void ds28e30_write(struct gpio_desc *line, u8 byte)
{
	unsigned long flags;
	int i;

	for (i = 0; i < BITS_PER_BYTE; i++) {
		local_irq_save(flags);
		gpiod_set_value(line, 0);
		if (byte & BIT(i))
			ndelay(500);
		else
			udelay(10);
		gpiod_set_value(line, 1);
		local_irq_restore(flags);
		udelay(byte & BIT(i) ? 16 : 6);
	}
}

/* The chip pulls the line down for a 0, but only for the first 2 us */
static u8 ds28e30_read(struct gpio_desc *line, unsigned int sample_ns)
{
	unsigned long flags;
	u8 byte = 0;
	int i;

	for (i = 0; i < BITS_PER_BYTE; i++) {
		local_irq_save(flags);
		gpiod_set_value(line, 0);
		ndelay(300);
		gpiod_set_value(line, 1);
		ndelay(sample_ns);
		if (gpiod_get_value(line))
			byte |= BIT(i);
		local_irq_restore(flags);
		udelay(11);
	}

	return byte;
}

static int ds28e30_read_page(struct gpio_desc *line, u8 page, u8 *data,
			     unsigned int wait_ms, unsigned int sample_ns)
{
	/* Start, length, command and its parameter, checksum of the chip */
	u8 cmd[4 + DS28E30_CRC_SIZE] = {
		DS28E30_START, 2, DS28E30_READ_MEMORY, page
	};
	/* Length, result, data, checksum */
	u8 answer[2 + DS28E30_PAGE_SIZE + DS28E30_CRC_SIZE];
	int i;

	if (!ds28e30_reset(line))
		return -ENODEV;

	ds28e30_write(line, ONE_WIRE_SKIP_ROM);
	for (i = 0; i < 4; i++)
		ds28e30_write(line, cmd[i]);
	for (; i < sizeof(cmd); i++)
		cmd[i] = ds28e30_read(line, sample_ns);

	/* Without the release byte the chip doesn't run a garbled command */
	if (crc16(0, cmd, sizeof(cmd)) != DS28E30_CRC_OK)
		return -EIO;

	ds28e30_write(line, DS28E30_RELEASE);
	msleep(wait_ms);

	/* An empty byte comes first */
	ds28e30_read(line, sample_ns);
	for (i = 0; i < sizeof(answer); i++)
		answer[i] = ds28e30_read(line, sample_ns);

	if (answer[0] != 1 + DS28E30_PAGE_SIZE ||
	    crc16(0, answer, sizeof(answer)) != DS28E30_CRC_OK)
		return -EIO;

	if (answer[1] != DS28E30_SUCCESS)
		return -EPROTO;

	memcpy(data, &answer[2], DS28E30_PAGE_SIZE);

	return 0;
}

/* The serial number of a battery starts with two letters for its maker */
static int xiaomi_battery_id_maker(const u8 *serial)
{
	if (serial[0] == 'N' && (serial[1] == 'I' || serial[1] == 'V'))
		return BATTERY_ID_NVT;
	if (serial[0] == 'S' && (serial[1] == 'I' || serial[1] == 'L'))
		return BATTERY_ID_SCUD;

	return -ENODEV;
}

static int xiaomi_battery_id_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u8 data[DS28E30_PAGE_SIZE];
	struct gpio_desc *line;
	int maker, i, rc = -ENODEV;
	size_t size;
	u8 *id;

	id = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_CHARGER_BATTERY_INFO, &size);
	if (IS_ERR(id))
		return dev_err_probe(dev, PTR_ERR(id),
				     "No shared memory for the battery\n");
	if (size <= BATTERY_ID_OFFSET)
		return dev_err_probe(dev, -EINVAL,
				     "Shared memory has only %zu bytes\n", size);
	id += BATTERY_ID_OFFSET;

	if (*id & BATTERY_ID_VERIFIED) {
		dev_info(dev, "Battery known to the bootloader, id 0x%02x\n", *id);
		return 0;
	}

	line = devm_gpiod_get(dev, "data", GPIOD_OUT_HIGH);
	if (IS_ERR(line))
		return dev_err_probe(dev, PTR_ERR(line), "No data line\n");

	for (i = 0; i < ARRAY_SIZE(battery_id_attempts) && rc; i++) {
		/* The chip lives on the data line and may just have got power */
		msleep((i + 1) * BATTERY_ID_PAUSE_MS);
		/* Page 0 is the serial number of the battery */
		rc = ds28e30_read_page(line, 0, data,
				       battery_id_attempts[i].wait_ms,
				       battery_id_attempts[i].sample_ns);
	}
	if (rc)
		return dev_err_probe(dev, rc, "Can't read the battery's chip\n");

	maker = xiaomi_battery_id_maker(data);
	if (maker < 0)
		return dev_err_probe(dev, maker, "Unknown battery maker %02x %02x\n",
				     data[0], data[1]);

	*id = (*id & ~BATTERY_ID_MAKER) | BATTERY_ID_VERIFIED |
		BATTERY_ID_CHIP_OK | maker;
	/* The write must be over before anybody starts the subsystem */
	wmb();

	dev_info(dev, "Battery id 0x%02x, read at attempt %d\n", *id, i);

	return 0;
}

static const struct of_device_id xiaomi_battery_id_of_match[] = {
	{ .compatible = "xiaomi,breeze-battery-id" },
	{ }
};
MODULE_DEVICE_TABLE(of, xiaomi_battery_id_of_match);

static struct platform_driver xiaomi_battery_id_driver = {
	.driver = {
		.name = "xiaomi_battery_id",
		.of_match_table = xiaomi_battery_id_of_match,
	},
	.probe = xiaomi_battery_id_probe,
};
module_platform_driver(xiaomi_battery_id_driver);

MODULE_DESCRIPTION("Battery maker of Xiaomi phones");
MODULE_LICENSE("GPL");
