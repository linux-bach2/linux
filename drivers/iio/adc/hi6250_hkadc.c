// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi6250 (Kirin 659) HKADC, read through the LPM3 firmware.
 *
 * The AP has no direct access to the HKADC: like the vendor hisi_adc.c, every conversion is a
 * request to the LPM3 over the IPC block (e896b000, the hi3660-mbox node):
 *
 *   TX  mailbox 16, AP (bit 0) -> LPM3 (bit 3), automatic ack:
 *       DATA0 = 0x000b020c (src AP, obj HKADC 0x0b, cmd 0x02, type 0x0c), DATA1 = channel
 *   RX  mailbox 0, LPM3 -> AP:
 *       DATA0 = 0x080b020c, DATA1 = code << 16 | error << 8 | channel
 *
 * The code is 12 bits against a 1.8 V reference (channel 15, XOADC: 15 bits). The reply
 * arrives within a few ms; this driver polls for it instead of taking the mailbox-0 interrupt,
 * and acks every message in mailbox 0 the way the vendor driver does (clear DATA, ICLR, and
 * SEND when the mailbox is not in automatic-ack mode). Mailbox 0 and 16 have no other user on
 * mainline; the hi3660-mbox driver owns the mapping and uses mailboxes 13 and 14.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/iio/iio.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

#define MB(m)			((m) << 6)
#define MB_SRC			0x00
#define MB_DSET			0x04
#define MB_MODE			0x10
#define MB_IMASK		0x14
#define MB_ICLR			0x18
#define MB_SEND			0x1c
#define MB_DATA(i)		(0x20 + 4 * (i))
#define MB_DATA_WORDS		8
#define IPC_LOCK		0xa00
#define IPC_UNLOCK_KEY		0x1acce551

#define MODE_AUTO_ACK		BIT(0)
#define ST_IDLE			BIT(4)
#define ST_DEST			BIT(6)
#define ST_ACK			BIT(7)

#define TX_MBOX			16
#define RX_MBOX			0
#define AP_BIT			0
#define AP_BITS			(BIT(0) | BIT(1))
#define LPM3_BIT		3

#define HKADC_REQ		0x000b020c
#define HKADC_RSP		0x080b020c
#define HKADC_CHANNELS		19
#define HKADC_XOADC		15
#define HKADC_TIMEOUT_MS	1500	/* vendor ADC_IPC_TIMEOUT */
#define TX_FREE_TIMEOUT_MS	300

struct hi6250_hkadc {
	struct device *dev;
	void __iomem *ipc;
	struct mutex lock;	/* one request in flight */
};

static u32 mb_read(struct hi6250_hkadc *h, int m, u32 reg)
{
	return readl(h->ipc + MB(m) + reg);
}

static void mb_write(struct hi6250_hkadc *h, int m, u32 reg, u32 v)
{
	writel(v, h->ipc + MB(m) + reg);
}

/* Wait until mailbox 16 is idle; release it if it is still in the ACK state of our last send. */
static int hkadc_tx_free(struct hi6250_hkadc *h)
{
	unsigned long end = jiffies + msecs_to_jiffies(TX_FREE_TIMEOUT_MS);
	u32 mode;

	for (;;) {
		mode = mb_read(h, TX_MBOX, MB_MODE);
		if (mode & ST_ACK) {
			mb_write(h, TX_MBOX, MB_IMASK, ~0u);
			mb_write(h, TX_MBOX, MB_SRC, BIT(AP_BIT));
			mode = mb_read(h, TX_MBOX, MB_MODE);
		}
		if (mode & ST_IDLE)
			return 0;
		if (time_after(jiffies, end))
			return -EBUSY;
		usleep_range(500, 1000);
	}
}

static int hkadc_send(struct hi6250_hkadc *h, unsigned int ch)
{
	int ret;

	writel(IPC_UNLOCK_KEY, h->ipc + IPC_LOCK);
	if (readl(h->ipc + IPC_LOCK))
		return -EIO;
	ret = hkadc_tx_free(h);
	if (ret)
		return ret;
	mb_write(h, TX_MBOX, MB_SRC, BIT(AP_BIT));
	if (!(mb_read(h, TX_MBOX, MB_SRC) & BIT(AP_BIT)))
		return -EBUSY;
	mb_write(h, TX_MBOX, MB_IMASK, ~(u32)BIT(LPM3_BIT));
	mb_write(h, TX_MBOX, MB_DSET, BIT(LPM3_BIT));
	mb_write(h, TX_MBOX, MB_MODE, MODE_AUTO_ACK);
	mb_write(h, TX_MBOX, MB_DATA(0), HKADC_REQ);
	mb_write(h, TX_MBOX, MB_DATA(1), ch);
	mb_write(h, TX_MBOX, MB_SEND, BIT(AP_BIT));
	return 0;
}

/* vendor hisi_mdev_clr_irq_and_ack() */
static void hkadc_rx_ack(struct hi6250_hkadc *h)
{
	u32 todo, mode;
	int i;

	for (i = 0; i < MB_DATA_WORDS; i++)
		mb_write(h, RX_MBOX, MB_DATA(i), 0);
	todo = AP_BITS & ~mb_read(h, RX_MBOX, MB_IMASK);
	mb_write(h, RX_MBOX, MB_ICLR, todo);
	mode = mb_read(h, RX_MBOX, MB_MODE);
	if ((mode & ST_DEST) && !(mode & MODE_AUTO_ACK))
		mb_write(h, RX_MBOX, MB_SEND, todo);
}

static int hkadc_read(struct hi6250_hkadc *h, unsigned int ch, int *code)
{
	unsigned long end;
	u32 d0, d1;
	int ret;

	mutex_lock(&h->lock);
	ret = hkadc_send(h, ch);
	if (ret) {
		dev_err_ratelimited(h->dev, "ch%u: request not sent (%d), tx mode %#x\n", ch, ret,
				    mb_read(h, TX_MBOX, MB_MODE));
		goto out;
	}
	end = jiffies + msecs_to_jiffies(HKADC_TIMEOUT_MS);
	for (;;) {
		usleep_range(300, 600);
		if (mb_read(h, RX_MBOX, MB_MODE) & ST_DEST) {
			d0 = mb_read(h, RX_MBOX, MB_DATA(0));
			d1 = mb_read(h, RX_MBOX, MB_DATA(1));
			hkadc_rx_ack(h);
			if (d0 == HKADC_RSP && (d1 & 0xff) == ch) {
				if ((d1 >> 8) & 0xff) {
					dev_err_ratelimited(h->dev, "ch%u: LPM3 error reply %#x\n", ch, d1);
					ret = -EIO;
				} else {
					*code = d1 >> 16;
				}
				break;
			}
			dev_warn_ratelimited(h->dev, "acked foreign mailbox-0 message %#x %#x\n", d0, d1);
		}
		if (time_after(jiffies, end)) {
			dev_err_ratelimited(h->dev, "ch%u: no reply in %d ms\n", ch, HKADC_TIMEOUT_MS);
			ret = -ETIMEDOUT;
			break;
		}
	}
	hkadc_tx_free(h);
out:
	mutex_unlock(&h->lock);
	return ret;
}

static int hi6250_hkadc_read_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
				 int *val, int *val2, long mask)
{
	struct hi6250_hkadc *h = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = hkadc_read(h, chan->channel, val);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 1800;
		*val2 = chan->channel == HKADC_XOADC ? 32767 : 4095;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info hi6250_hkadc_info = {
	.read_raw = hi6250_hkadc_read_raw,
};

#define HKADC_CHAN(n) {						\
	.type = IIO_VOLTAGE,					\
	.indexed = 1,						\
	.channel = (n),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
			      BIT(IIO_CHAN_INFO_SCALE),		\
}

static const struct iio_chan_spec hi6250_hkadc_channels[HKADC_CHANNELS] = {
	HKADC_CHAN(0), HKADC_CHAN(1), HKADC_CHAN(2), HKADC_CHAN(3), HKADC_CHAN(4),
	HKADC_CHAN(5), HKADC_CHAN(6), HKADC_CHAN(7), HKADC_CHAN(8), HKADC_CHAN(9),
	HKADC_CHAN(10), HKADC_CHAN(11), HKADC_CHAN(12), HKADC_CHAN(13), HKADC_CHAN(14),
	HKADC_CHAN(15), HKADC_CHAN(16), HKADC_CHAN(17), HKADC_CHAN(18),
};

static int hi6250_hkadc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *ipc_np;
	struct iio_dev *indio_dev;
	struct hi6250_hkadc *h;
	struct resource res;
	int ret, code;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*h));
	if (!indio_dev)
		return -ENOMEM;
	h = iio_priv(indio_dev);
	h->dev = dev;
	mutex_init(&h->lock);

	/* The IPC block is the hi3660-mbox node's region: map it without claiming it. */
	ipc_np = of_parse_phandle(dev->of_node, "hisilicon,ipc", 0);
	if (!ipc_np)
		return dev_err_probe(dev, -ENODEV, "no hisilicon,ipc phandle\n");
	ret = of_address_to_resource(ipc_np, 0, &res);
	of_node_put(ipc_np);
	if (ret)
		return dev_err_probe(dev, ret, "no IPC register range\n");
	h->ipc = devm_ioremap(dev, res.start, resource_size(&res));
	if (!h->ipc)
		return -ENOMEM;

	indio_dev->name = "hi6250-hkadc";
	indio_dev->info = &hi6250_hkadc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = hi6250_hkadc_channels;
	indio_dev->num_channels = ARRAY_SIZE(hi6250_hkadc_channels);

	/* One conversion now, so a dead link shows at boot (the battery NTC, channel 10). */
	ret = hkadc_read(h, 10, &code);
	if (ret)
		dev_warn(dev, "test conversion of ch10 failed (%d)\n", ret);
	else
		dev_info(dev, "LPM3 HKADC via IPC mailbox %d/%d: ch10 = %d\n", TX_MBOX, RX_MBOX, code);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id hi6250_hkadc_of_match[] = {
	{ .compatible = "hisilicon,hi6250-hkadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi6250_hkadc_of_match);

static struct platform_driver hi6250_hkadc_driver = {
	.probe = hi6250_hkadc_probe,
	.driver = {
		.name = "hi6250-hkadc",
		.of_match_table = hi6250_hkadc_of_match,
	},
};
module_platform_driver(hi6250_hkadc_driver);

MODULE_DESCRIPTION("HiSilicon Hi6250 HKADC through the LPM3 IPC");
MODULE_LICENSE("GPL");
