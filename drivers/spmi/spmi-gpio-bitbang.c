// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI controller bit-banged on two GPIOs
 *
 * The bus between the Pixel's application processor and the modem's PMIC
 * and clock buffer has no controller of its own: Google's kernel drives it
 * from two GPIO lines (google-modules/soc/gs/drivers/spmi/spmi_bit_bang.c).
 * The frame timing here follows that driver: a clock edge per bit, the data
 * line changed right after the rising edge, with one delay per half period.
 *
 * Only the register commands, and only as bus master, are supported.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spmi.h>

#define SPMI_BB_CMD_BITS	12	/* slave ID (4) and command (8) */
#define SPMI_BB_DATA_BITS	8
#define SPMI_BB_DELAY_US	100	/* the default half period */

struct spmi_bb {
	struct gpio_desc *clk;
	struct gpio_desc *dat;
	unsigned int delay_us;
	struct mutex lock;	/* one transaction on the wires at a time */
};

static void bb_clk(struct spmi_bb *bb, int level)
{
	gpiod_set_value_cansleep(bb->clk, level);
}

static void bb_dat(struct spmi_bb *bb, int level)
{
	gpiod_set_value_cansleep(bb->dat, level);
}

static void bb_dat_out(struct spmi_bb *bb, int level)
{
	gpiod_direction_output(bb->dat, level);
}

static void bb_dat_in(struct spmi_bb *bb)
{
	gpiod_direction_input(bb->dat);
}

static void bb_delay(struct spmi_bb *bb)
{
	udelay(bb->delay_us);
}

/* One clock cycle with the data line left alone (the slave drives it) */
static void bb_clock_cycle(struct spmi_bb *bb)
{
	bb_clk(bb, 1);
	bb_delay(bb);
	bb_clk(bb, 0);
	bb_delay(bb);
}

/* The parity bit makes the number of ones in a frame, parity included, odd */
static unsigned int bb_parity(u32 data, unsigned int nbits)
{
	return !(hweight32(data & GENMASK(nbits - 1, 0)) & 1);
}

static void bb_send(struct spmi_bb *bb, u32 data, unsigned int nbits)
{
	bb_clk(bb, 0);
	while (nbits--) {
		bb_clk(bb, 1);
		bb_dat(bb, !!(data & BIT(nbits)));
		bb_delay(bb);
		bb_clk(bb, 0);
		bb_delay(bb);
	}
}

static void bb_send_frame(struct spmi_bb *bb, u32 data, unsigned int nbits)
{
	bb_send(bb, data << 1 | bb_parity(data, nbits), nbits + 1);
}

/* Return: 0, or -EIO when the frame's parity is wrong (@data is still set) */
static int bb_recv_frame(struct spmi_bb *bb, u8 *data, unsigned int nbits)
{
	u32 raw = 0;
	unsigned int i;

	bb_clk(bb, 0);
	for (i = 0; i < nbits + 1; i++) {
		bb_clk(bb, 1);
		raw = raw << 1 | !!gpiod_get_value_cansleep(bb->dat);
		bb_delay(bb);
		bb_clk(bb, 0);
		bb_delay(bb);
	}
	*data = raw >> 1;

	return (raw & 1) == bb_parity(raw >> 1, nbits) ? 0 : -EIO;
}

/* Start of sequence: the data line pulses high for one half period */
static void bb_ssc(struct spmi_bb *bb)
{
	bb_dat_out(bb, 0);
	bb_clk(bb, 0);
	bb_dat(bb, 1);
	bb_delay(bb);
	bb_dat(bb, 0);
	bb_delay(bb);
}

static void bb_park(struct spmi_bb *bb)
{
	bb_clk(bb, 1);
	bb_dat(bb, 0);
	bb_delay(bb);
	bb_dat_in(bb);
	bb_clk(bb, 0);
	bb_delay(bb);
}

/* Return: true when the slave acknowledged (data line high after the park) */
static bool bb_recv_ack(struct spmi_bb *bb)
{
	bool ack;

	bb_park(bb);
	bb_clk(bb, 1);
	bb_delay(bb);
	bb_clk(bb, 0);
	ack = gpiod_get_value_cansleep(bb->dat);
	bb_delay(bb);
	bb_park(bb);

	return ack;
}

/* Bus arbitration, then the master keeps the bus: A, C, and the four MPL bits */
static void bb_arbitrate(struct spmi_bb *bb)
{
	bb_dat_out(bb, 0);
	bb_clk(bb, 0);
	bb_delay(bb);
	bb_delay(bb);

	bb_dat(bb, 1);
	bb_delay(bb);
	bb_delay(bb);
	bb_delay(bb);
	bb_delay(bb);
	bb_delay(bb);

	bb_clock_cycle(bb);		/* first clock */

	bb_clk(bb, 1);			/* bus park cycle */
	bb_dat(bb, 0);
	bb_delay(bb);
	bb_clk(bb, 0);
	bb_delay(bb);

	bb_clk(bb, 1);			/* C */
	bb_dat(bb, 1);
	bb_delay(bb);
	bb_clk(bb, 0);
	bb_delay(bb);

	bb_clk(bb, 1);			/* A */
	bb_dat(bb, 0);
	bb_dat_in(bb);
	bb_delay(bb);
	bb_clk(bb, 0);
	bb_delay(bb);

	bb_clock_cycle(bb);		/* extra clock */
	bb_clock_cycle(bb);		/* MPL0 */
	bb_clock_cycle(bb);		/* MPL1 */
	bb_clock_cycle(bb);		/* MPL2 */

	bb_clk(bb, 1);			/* MPL3: the master drives it high */
	bb_dat_out(bb, 1);
	bb_delay(bb);
	bb_clk(bb, 0);
	bb_delay(bb);

	bb_dat(bb, 0);
}

/* The command byte and the address bytes that follow it */
static int bb_cmd_byte(u8 opc, u16 addr, u8 *cmd, u8 *alen, size_t len)
{
	switch (opc) {
	case SPMI_CMD_WRITE:
	case SPMI_CMD_READ:
		*cmd = opc | (addr & 0x1f);
		*alen = 0;
		return 0;
	case SPMI_CMD_EXT_WRITE:
	case SPMI_CMD_EXT_READ:
		*cmd = opc | ((len - 1) & 0x0f);
		*alen = 1;
		return 0;
	case SPMI_CMD_EXT_WRITEL:
	case SPMI_CMD_EXT_READL:
		*cmd = opc | ((len - 1) & 0x07);
		*alen = 2;
		return 0;
	}

	return -EOPNOTSUPP;
}

static void bb_send_header(struct spmi_bb *bb, u8 sid, u8 cmd, u8 alen, u16 addr)
{
	bb_ssc(bb);
	bb_send_frame(bb, (sid & 0xf) << 8 | cmd, SPMI_BB_CMD_BITS);
	if (alen == 2)
		bb_send_frame(bb, addr >> 8, SPMI_BB_DATA_BITS);
	if (alen)
		bb_send_frame(bb, addr & 0xff, SPMI_BB_DATA_BITS);
}

static int spmi_bb_write_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			     u16 addr, const u8 *buf, size_t len)
{
	struct spmi_bb *bb = spmi_controller_get_drvdata(ctrl);
	u8 cmd, alen;
	size_t i;
	int ret;

	ret = bb_cmd_byte(opc, addr, &cmd, &alen, len);
	if (ret)
		return ret;

	mutex_lock(&bb->lock);
	bb_dat_out(bb, 0);
	gpiod_direction_output(bb->clk, 0);
	bb_arbitrate(bb);
	bb_send_header(bb, sid, cmd, alen, addr);
	for (i = 0; i < (opc == SPMI_CMD_WRITE ? 1 : len); i++)
		bb_send_frame(bb, buf[i], SPMI_BB_DATA_BITS);
	ret = bb_recv_ack(bb) ? 0 : -EIO;
	gpiod_direction_input(bb->clk);
	bb_dat_in(bb);
	mutex_unlock(&bb->lock);

	if (ret)
		dev_dbg(&ctrl->dev, "write sid %u cmd %#x addr %#x: no ACK\n",
			sid, cmd, addr);
	return ret;
}

static int spmi_bb_read_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			    u16 addr, u8 *buf, size_t len)
{
	struct spmi_bb *bb = spmi_controller_get_drvdata(ctrl);
	u8 cmd, alen;
	size_t i, n;
	int ret, err;

	ret = bb_cmd_byte(opc, addr, &cmd, &alen, len);
	if (ret)
		return ret;
	n = opc == SPMI_CMD_READ ? 1 : len;

	mutex_lock(&bb->lock);
	bb_dat_out(bb, 0);
	gpiod_direction_output(bb->clk, 0);
	bb_arbitrate(bb);
	bb_send_header(bb, sid, cmd, alen, addr);
	bb_park(bb);
	for (i = 0; i < n; i++) {
		err = bb_recv_frame(bb, &buf[i], SPMI_BB_DATA_BITS);
		if (err && !ret)
			ret = err;
	}
	bb_park(bb);
	gpiod_direction_input(bb->clk);
	bb_dat_in(bb);
	mutex_unlock(&bb->lock);

	if (ret)
		dev_warn_ratelimited(&ctrl->dev, "read sid %u cmd %#x addr %#x: bad parity, first byte %#x\n",
			sid, cmd, addr, buf[0]);
	return ret;
}

static int spmi_bb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spmi_controller *ctrl;
	struct spmi_bb *bb;
	u32 delay_us = SPMI_BB_DELAY_US;
	int ret;

	ctrl = devm_spmi_controller_alloc(dev, sizeof(*bb));
	if (IS_ERR(ctrl))
		return PTR_ERR(ctrl);
	bb = spmi_controller_get_drvdata(ctrl);
	mutex_init(&bb->lock);

	/* Both lines stay inputs until the first transaction */
	bb->clk = devm_gpiod_get(dev, "clk", GPIOD_IN);
	if (IS_ERR(bb->clk))
		return dev_err_probe(dev, PTR_ERR(bb->clk), "clk-gpios\n");
	bb->dat = devm_gpiod_get(dev, "dat", GPIOD_IN);
	if (IS_ERR(bb->dat))
		return dev_err_probe(dev, PTR_ERR(bb->dat), "dat-gpios\n");

	of_property_read_u32(dev->of_node, "delay_us", &delay_us);
	bb->delay_us = delay_us;

	ctrl->read_cmd = spmi_bb_read_cmd;
	ctrl->write_cmd = spmi_bb_write_cmd;

	ret = devm_spmi_controller_add(dev, ctrl);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add the controller\n");

	dev_info(dev, "bit-banged SPMI, %u us half period\n", bb->delay_us);
	return 0;
}

static const struct of_device_id spmi_bb_of_match[] = {
	{ .compatible = "google,bitbang-spmi-controller" },
	{ }
};
MODULE_DEVICE_TABLE(of, spmi_bb_of_match);

static struct platform_driver spmi_bb_driver = {
	.probe = spmi_bb_probe,
	.driver = {
		.name = "spmi-gpio-bitbang",
		.of_match_table = spmi_bb_of_match,
	},
};
module_platform_driver(spmi_bb_driver);

MODULE_DESCRIPTION("SPMI controller bit-banged on two GPIOs");
MODULE_LICENSE("GPL");
