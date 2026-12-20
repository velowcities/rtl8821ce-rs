// SPDX-License-Identifier: GPL-2.0
/*
 * Linux PCI + mac80211 + NAPI FFI shim for rtl8821ce-rs (v0.2).
 *
 * All hardware state machines (power sequencing, efuse decoding, IDDMA FW
 * download, MAC/PHY/RF/TX-power tables, IQK, antenna diversity, BT-coex,
 * firmware LPS, and descriptor codecs) run in the no_std Rust core.
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/workqueue.h>
#include <linux/atomic.h>
#include <net/mac80211.h>
#include "shim_ffi.h"

#define RTL8821CE_VENDOR_ID		0x10ec
#define RTL8821CE_DEVICE_ID_B821	0xb821
#define RTL8821CE_DEVICE_ID_C821	0xc821

static bool rtw_disable_msi;
static bool rtw_disable_lps;
static bool rtw_dump_regs;
static int rtw_rx_debug;
static int rtw_antdiv_mode = 2; /* 2 = AutoByEfuse (Windows AntDiv=2) */
static int rtw_txpwr_boost;     /* -8..8 index units, 0 = regulatory */
static int rtw_debug;           /* verbose debug logging (0=off) */
module_param_named(disable_msi, rtw_disable_msi, bool, 0644);
module_param_named(disable_lps, rtw_disable_lps, bool, 0644);
module_param_named(dump_regs, rtw_dump_regs, bool, 0444);
module_param_named(rx_debug, rtw_rx_debug, int, 0444);
module_param_named(antdiv_mode, rtw_antdiv_mode, int, 0644);
module_param_named(txpwr_boost, rtw_txpwr_boost, int, 0644);
module_param_named(debug, rtw_debug, int, 0644);
MODULE_PARM_DESC(disable_msi, "Disable MSI interrupts (use legacy INTx)");
MODULE_PARM_DESC(disable_lps, "Disable firmware Leisure-PS");
MODULE_PARM_DESC(antdiv_mode, "Antenna diversity: 0=off 1=SW 2=auto(efuse) 3=HW 4=main 5=aux");
MODULE_PARM_DESC(txpwr_boost, "TX power boost in index units (-8..8), default 0");

#define TX_DESC_SZ			48
#define TX_BD_SZ			16
#define RX_BD_SZ			8
#define RX_BUF_SZ			(11454 + 24)
#define RX_RING_LEN			512
#define TX_RING_MAX			256
#define TX_QUEUE_COUNT			8
#define H2C_PKT_SIZE			32

#define RTK_PCI_CTRL			0x0300
#define RTK_PCI_TXBD_DESA_BCNQ		0x0308
#define RTK_PCI_TXBD_DESA_MGMTQ		0x0310
#define RTK_PCI_TXBD_DESA_VOQ		0x0318
#define RTK_PCI_TXBD_DESA_VIQ		0x0320
#define RTK_PCI_TXBD_DESA_BEQ		0x0328
#define RTK_PCI_TXBD_DESA_BKQ		0x0330
#define RTK_PCI_TXBD_DESA_HI0Q		0x0340
#define RTK_PCI_TXBD_DESA_H2CQ		0x1320
#define RTK_PCI_RXBD_DESA_MPDUQ		0x0338

#define RTK_PCI_TXBD_NUM_MGMTQ		0x0380
#define RTK_PCI_RXBD_NUM_MPDUQ		0x0382
#define RTK_PCI_TXBD_NUM_VOQ		0x0384
#define RTK_PCI_TXBD_NUM_VIQ		0x0386
#define RTK_PCI_TXBD_NUM_BEQ		0x0388
#define RTK_PCI_TXBD_NUM_BKQ		0x038a
#define RTK_PCI_TXBD_NUM_HI0Q		0x038c
#define RTK_PCI_TXBD_NUM_H2CQ		0x1328

#define RTK_PCI_TXBD_IDX_VOQ		0x03a0
#define RTK_PCI_TXBD_IDX_VIQ		0x03a4
#define RTK_PCI_TXBD_IDX_BEQ		0x03a8
#define RTK_PCI_TXBD_IDX_BKQ		0x03ac
#define RTK_PCI_TXBD_IDX_MGMTQ		0x03b0
#define RTK_PCI_RXBD_IDX_MPDUQ		0x03b4
#define RTK_PCI_TXBD_IDX_HI0Q		0x03b8
#define RTK_PCI_TXBD_IDX_H2CQ		0x132c
#define RTK_PCI_TXBD_RWPTR_CLR		0x039c
#define RTK_PCI_TXBD_H2CQ_CSR		0x1330
#define BIT_CLR_H2CQ_HOST_IDX		BIT(16)
#define BIT_CLR_H2CQ_HW_IDX		BIT(8)
#define RTK_PCI_TXBD_BCN_WORK		0x0383
#define BIT_PCI_BCNQ_FLAG		BIT(4)

#define REG_HIMR0			0x00b0
#define REG_HISR0			0x00b4
#define REG_HIMR1			0x00b8
#define REG_HISR1			0x00bc
#define REG_HIMR3			0x10b8
#define REG_HISR3			0x10bc

#define IMR_ROK				BIT(0)
#define IMR_RDU				BIT(1)
#define IMR_VODOK			BIT(2)
#define IMR_VIDOK			BIT(3)
#define IMR_BEDOK			BIT(4)
#define IMR_BKDOK			BIT(5)
#define IMR_MGNTDOK			BIT(6)
#define IMR_HIGHDOK			BIT(7)
#define IMR_C2HCMD			BIT(10)
#define IMR0_DEFAULT			(IMR_ROK | IMR_RDU | IMR_VODOK | IMR_VIDOK | \
					 IMR_BEDOK | IMR_BKDOK | IMR_MGNTDOK | IMR_HIGHDOK | IMR_C2HCMD)
#define IMR_H2CDOK			BIT(16)
#define IMR3_DEFAULT			IMR_H2CDOK

/* ---- Supported Bands (2.4 GHz + 5 GHz HT/VHT) --------------------------- */
static struct ieee80211_channel rtl_channels_2g[] = {
	{ .center_freq = 2412, .hw_value = 1 },
	{ .center_freq = 2417, .hw_value = 2 },
	{ .center_freq = 2422, .hw_value = 3 },
	{ .center_freq = 2427, .hw_value = 4 },
	{ .center_freq = 2432, .hw_value = 5 },
	{ .center_freq = 2437, .hw_value = 6 },
	{ .center_freq = 2442, .hw_value = 7 },
	{ .center_freq = 2447, .hw_value = 8 },
	{ .center_freq = 2452, .hw_value = 9 },
	{ .center_freq = 2457, .hw_value = 10 },
	{ .center_freq = 2462, .hw_value = 11 },
	{ .center_freq = 2467, .hw_value = 12 },
	{ .center_freq = 2472, .hw_value = 13 },
	{ .center_freq = 2484, .hw_value = 14 },
};

static struct ieee80211_channel rtl_channels_5g[] = {
	{ .center_freq = 5180, .hw_value = 36 },
	{ .center_freq = 5200, .hw_value = 40 },
	{ .center_freq = 5220, .hw_value = 44 },
	{ .center_freq = 5240, .hw_value = 48 },
	{ .center_freq = 5260, .hw_value = 52 },
	{ .center_freq = 5280, .hw_value = 56 },
	{ .center_freq = 5300, .hw_value = 60 },
	{ .center_freq = 5320, .hw_value = 64 },
	{ .center_freq = 5500, .hw_value = 100 },
	{ .center_freq = 5520, .hw_value = 104 },
	{ .center_freq = 5540, .hw_value = 108 },
	{ .center_freq = 5560, .hw_value = 112 },
	{ .center_freq = 5580, .hw_value = 116 },
	{ .center_freq = 5600, .hw_value = 120 },
	{ .center_freq = 5620, .hw_value = 124 },
	{ .center_freq = 5640, .hw_value = 128 },
	{ .center_freq = 5660, .hw_value = 132 },
	{ .center_freq = 5680, .hw_value = 136 },
	{ .center_freq = 5700, .hw_value = 140 },
	{ .center_freq = 5720, .hw_value = 144 },
	{ .center_freq = 5745, .hw_value = 149 },
	{ .center_freq = 5765, .hw_value = 153 },
	{ .center_freq = 5785, .hw_value = 157 },
	{ .center_freq = 5805, .hw_value = 161 },
	{ .center_freq = 5825, .hw_value = 165, .flags = IEEE80211_CHAN_NO_HT40MINUS },
};

static struct ieee80211_rate rtl_rates[] = {
	{ .bitrate = 10, .hw_value = 0x00 },
	{ .bitrate = 20, .hw_value = 0x01 },
	{ .bitrate = 55, .hw_value = 0x02 },
	{ .bitrate = 110, .hw_value = 0x03 },
	{ .bitrate = 60, .hw_value = 0x04 },
	{ .bitrate = 90, .hw_value = 0x05 },
	{ .bitrate = 120, .hw_value = 0x06 },
	{ .bitrate = 180, .hw_value = 0x07 },
	{ .bitrate = 240, .hw_value = 0x08 },
	{ .bitrate = 360, .hw_value = 0x09 },
	{ .bitrate = 480, .hw_value = 0x0a },
	{ .bitrate = 540, .hw_value = 0x0b },
};

/* Two 8-byte buffer descriptors per TX slot (rtw_pci_tx_buffer_desc). */
struct rtl_tx_bd {
	__le16 buf_size;
	__le16 psb_len;
	__le32 dma;
} __packed;

struct rtl_rx_bd {
	__le16 buf_size;
	__le16 total_pkt_size;
	__le32 dma;
} __packed;

struct rtl_tx_ring_mem {
	u8 *bd_head;
	dma_addr_t bd_dma;
	struct sk_buff *skbs[TX_RING_MAX];
	dma_addr_t dma[TX_RING_MAX];
	u32 wp;
	u32 rp;
	u32 len;
	bool stopped;
	u16 stopped_swq;
};

struct rtl_rx_ring_mem {
	u8 *bd_head;
	dma_addr_t bd_dma;
	struct sk_buff *skbs[RX_RING_LEN];
	dma_addr_t dma[RX_RING_LEN];
	u32 rp;
	u32 len;
};

/* Per-ieee80211_txq private data (hw->txq_data_size). */
struct rtl_txq {
	struct list_head list;
	unsigned long flags;
	bool queued;
	bool ba_requested;
};

#define RTL_TXQ_FLAG_AMPDU	0
#define RTL_TXQ_FLAG_BLOCK_BA	1

struct rtl_pci_shim;

static void rtl_txq_init_one(struct ieee80211_txq *txq);
static void rtl_txq_cleanup_one(struct rtl_pci_shim *s, struct ieee80211_txq *txq);
static void rtl_touch_activity(struct rtl_pci_shim *s);
static void rtl_dump_all_regs(struct rtl_pci_shim *s);

struct rtl_pci_shim {
	struct ieee80211_hw *hw;
	struct ieee80211_vif *vif;
	struct pci_dev *pdev;
	void __iomem *mmio;
	struct rtl_dev *rdev;

	struct ieee80211_supported_band band_2g;
	struct ieee80211_supported_band band_5g;

	spinlock_t hwirq_lock;
	spinlock_t irq_lock;
	struct napi_struct napi;
	struct net_device *dummy_dev;
	struct delayed_work watchdog_work;
	struct delayed_work lps_work;
	/* mac80211 TXQ / A-MPDU path */
	spinlock_t txq_lock;
	struct list_head txqs;
	struct tasklet_struct tx_tasklet;
	struct work_struct ba_work;
	struct ieee80211_sta *sta;

	struct rtl_tx_ring_mem tx_rings[TX_QUEUE_COUNT];
	struct rtl_rx_ring_mem rx_ring;

	struct sk_buff *rsvd_skb;
	dma_addr_t rsvd_dma;
	u32 rsvd_len;

	bool running;
	bool napi_started;
	bool associated;
	bool scanning;
	bool ps_enabled;
	unsigned long last_activity;
	bool pm_owned;
	u16 aid;

	/* temporary diagnostics */
	u32 dbg_tx_calls;
	u32 dbg_tx_no_run;
	u32 dbg_tx_cow_fail;
	u32 dbg_tx_map_err;
	u32 dbg_tx_full;
	u32 dbg_tx_kicked;
	u32 dbg_tx_data;
	u32 dbg_tx_agg;
	u32 wd_tx_bytes;
	u32 wd_rx_bytes;
	u8 last_rx_rate;
	u8 last_rx_evm;
	u32 dbg_irq_hard;
	u32 dbg_irq_thread;
	u32 dbg_irq_none;
	u32 dbg_napi_calls;
	u32 dbg_start_calls;
	u32 dbg_stop_calls;
	u32 dbg_scan_start;
	u32 dbg_scan_done;
	u32 dbg_cfg_calls;
	u32 dbg_last_hisr0;
	u32 dbg_last_hisr1;
	u32 dbg_last_hisr3;
	u32 dbg_desc_dumped;
	u8 dbg_regs_dumped;
	u32 dbg_rx_desc;
	u32 dbg_rx_c2h;
	u32 dbg_rx_crc;
	u32 dbg_rx_oob;
	u32 dbg_rx_ok;
	u32 dbg_rx_logged;

	enum nl80211_band current_band;
	u8 current_center_ch;
	u8 current_bw;
	u8 current_primary_idx;
	bool has_channel;

	bool bssid_valid;
	u8 bssid[ETH_ALEN];
	bool vif_mac_valid;
	u8 vif_mac[ETH_ALEN];

	bool sta_valid;
	bool sta_connected;
	u8 sta_rate_id;
	u8 sta_top_rate;
	u8 sta_bw;
	bool sta_sgi;
	bool sta_ldpc;
	bool sta_stbc;
	u8 sta_ampdu_density;
	u8 sta_ampdu_factor;
	u8 sta_vht_en;
	u32 sta_ra_mask;

	bool filter_promisc;
	bool filter_allmulti;
	bool filter_fcsfail;
	bool filter_control;
	bool filter_bcn_promisc;
	struct ieee80211_tx_queue_params edca_params[IEEE80211_NUM_ACS];
	bool edca_valid[IEEE80211_NUM_ACS];
	bool use_short_slot;

	u32 rts_threshold;

	u8 mac_addr[ETH_ALEN];
};

static const u32 tx_desa_regs[TX_QUEUE_COUNT] = {
	RTK_PCI_TXBD_DESA_BKQ, RTK_PCI_TXBD_DESA_BEQ, RTK_PCI_TXBD_DESA_VIQ,
	RTK_PCI_TXBD_DESA_VOQ, RTK_PCI_TXBD_DESA_MGMTQ, RTK_PCI_TXBD_DESA_HI0Q,
	RTK_PCI_TXBD_DESA_BCNQ, RTK_PCI_TXBD_DESA_H2CQ,
};

static const u32 tx_num_regs[TX_QUEUE_COUNT] = {
	RTK_PCI_TXBD_NUM_BKQ, RTK_PCI_TXBD_NUM_BEQ, RTK_PCI_TXBD_NUM_VIQ,
	RTK_PCI_TXBD_NUM_VOQ, RTK_PCI_TXBD_NUM_MGMTQ, RTK_PCI_TXBD_NUM_HI0Q,
	0, RTK_PCI_TXBD_NUM_H2CQ,
};

static const u32 tx_idx_regs[TX_QUEUE_COUNT] = {
	RTK_PCI_TXBD_IDX_BKQ, RTK_PCI_TXBD_IDX_BEQ, RTK_PCI_TXBD_IDX_VIQ,
	RTK_PCI_TXBD_IDX_VOQ, RTK_PCI_TXBD_IDX_MGMTQ, RTK_PCI_TXBD_IDX_HI0Q,
	0, RTK_PCI_TXBD_IDX_H2CQ,
};

static const u32 tx_ring_lens[TX_QUEUE_COUNT] = { 128, 256, 128, 128, 128, 128, 1, 128 };

/* ---- Host Ops VTable ---------------------------------------------------- */
static u8 shim_read8(void *ctx, u32 addr)
{
	struct rtl_pci_shim *s = ctx;
	return readb(s->mmio + addr);
}

static u16 shim_read16(void *ctx, u32 addr)
{
	struct rtl_pci_shim *s = ctx;
	return readw(s->mmio + addr);
}

static u32 shim_read32(void *ctx, u32 addr)
{
	struct rtl_pci_shim *s = ctx;
	return readl(s->mmio + addr);
}

static void shim_write8(void *ctx, u32 addr, u8 val)
{
	struct rtl_pci_shim *s = ctx;
	writeb(val, s->mmio + addr);
}

static void shim_write16(void *ctx, u32 addr, u16 val)
{
	struct rtl_pci_shim *s = ctx;
	writew(val, s->mmio + addr);
}

static void shim_write32(void *ctx, u32 addr, u32 val)
{
	struct rtl_pci_shim *s = ctx;
	writel(val, s->mmio + addr);
}

static u8 shim_cfg_read8(void *ctx, u32 offset)
{
	struct rtl_pci_shim *s = ctx;
	u8 val = 0;
	pci_read_config_byte(s->pdev, offset, &val);
	return val;
}

static void shim_cfg_write8(void *ctx, u32 offset, u8 val)
{
	struct rtl_pci_shim *s = ctx;
	pci_write_config_byte(s->pdev, offset, val);
}

static int shim_hci_setup(void *ctx);

static void shim_udelay(void *ctx, u32 us) { udelay(us); }
static void shim_msleep(void *ctx, u32 ms) { msleep(ms); }

static void shim_log(void *ctx, u8 level, const char *msg, u32 len)
{
	struct rtl_pci_shim *s = ctx;
	switch (level) {
	case RTL_LOG_ERR:  dev_err(&s->pdev->dev, "%.*s\n", (int)len, msg); break;
	case RTL_LOG_WARN: dev_warn(&s->pdev->dev, "%.*s\n", (int)len, msg); break;
	default:           dev_info(&s->pdev->dev, "%.*s\n", (int)len, msg); break;
	}
}

static inline u32 rtl_avail_desc(u32 wp, u32 rp, u32 len)
{
	if (rp > wp)
		return rp - wp - 1;
	return len - wp + rp - 1;
}

static void rtl_fill_tx_bd(u8 *bd_head, u32 idx, dma_addr_t dma,
			   u32 total_len, u32 payload_len, bool own)
{
	struct rtl_tx_bd *bd = (struct rtl_tx_bd *)(bd_head + idx * TX_BD_SZ);
	u16 pages = (u16)((total_len - 1) / 128 + 1);

	memset(bd, 0, TX_BD_SZ);
	bd[0].buf_size = cpu_to_le16(TX_DESC_SZ);
	bd[0].psb_len = cpu_to_le16((own ? BIT(15) : 0) | (pages & 0x7ff));
	bd[0].dma = cpu_to_le32((u32)dma);
	bd[1].buf_size = cpu_to_le16((u16)payload_len);
	bd[1].psb_len = 0;
	bd[1].dma = cpu_to_le32((u32)(dma + TX_DESC_SZ));
	wmb();
}

static void rtl_release_rsvd_page(struct rtl_pci_shim *s)
{
	struct rtl_tx_ring_mem *ring = &s->tx_rings[6];

	if (s->rsvd_skb) {
		dma_unmap_single(&s->pdev->dev, s->rsvd_dma, s->rsvd_len, DMA_TO_DEVICE);
		dev_kfree_skb_any(s->rsvd_skb);
		s->rsvd_skb = NULL;
		s->rsvd_dma = 0;
		s->rsvd_len = 0;
	}
	if (ring->bd_head)
		memset(ring->bd_head, 0, TX_BD_SZ);
}

/* Reserved-page chunk for firmware download: BCNQ slot 0, OWN set, keep mapped
 * until the next chunk (upstream frees the previous rsvd skb only there). */
static int shim_send_rsvd_pkt(void *ctx, u16 pg_addr, const u8 *buf, u32 len)
{
	struct rtl_pci_shim *s = ctx;
	struct rtl_tx_ring_mem *ring = &s->tx_rings[6];
	struct sk_buff *skb;
	dma_addr_t dma;
	u32 total = TX_DESC_SZ + len;
	u8 bckp_cr1, bckp_bcn, bckp_fwhw;
	int ret = 0;
	int i;

	(void)pg_addr;
	rtl_release_rsvd_page(s);

	if (total > 0x3ffff)
		return -EINVAL;
	skb = dev_alloc_skb(total);
	if (!skb)
		return -ENOMEM;
	skb_put_zero(skb, TX_DESC_SZ);
	skb_put_data(skb, buf, len);
	rtl8821ce_rs_encode_tx_desc(s->rdev, skb->data, (u16)len, 0, 16, 8, 0,
				    0, 0, false, false, false, false, true,
				    false, false, 0, 0, true, 0);

	dma = dma_map_single(&s->pdev->dev, skb->data, total, DMA_TO_DEVICE);
	if (dma_mapping_error(&s->pdev->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -EIO;
	}

	/* Upstream rtw_fw_write_data_rsvd_page(): switch MAC to software beacon
	 * mode for this chunk, mark the reserved head valid, disable hw beacon
	 * download, push the descriptor through BCNQ, wait for BCN_VALID, restore. */
	bckp_bcn = readb(s->mmio + 0x0550); /* REG_BCN_CTRL */
	writew((u16)(pg_addr & 0xfff) | (1u << 15), s->mmio + 0x0204); /* FIFOPAGE_CTRL_2: page + BCN_VALID_V1 */
	bckp_cr1 = readb(s->mmio + 0x0101); /* REG_CR + 1 */
	writeb(bckp_cr1 | 0x01, s->mmio + 0x0101); /* BIT_ENSWBCN >> 8 */
	writeb((bckp_bcn & ~(1u << 3)) | (1u << 4), s->mmio + 0x0550); /* clear EN_BCN_FUNCTION, set DIS_TSF_UDT */
	bckp_fwhw = readb(s->mmio + 0x0422); /* REG_FWHW_TXQ_CTRL + 2 */
	writeb(bckp_fwhw & ~(1u << 6), s->mmio + 0x0422); /* clear BIT_EN_BCNQ_DL >> 16 */

	rtl_fill_tx_bd(ring->bd_head, 0, dma, total, len, true);
	s->rsvd_skb = skb;
	s->rsvd_dma = dma;
	s->rsvd_len = total;
	writeb(readb(s->mmio + RTK_PCI_TXBD_BCN_WORK) | BIT_PCI_BCNQ_FLAG,
	       s->mmio + RTK_PCI_TXBD_BCN_WORK);

	for (i = 0; i < 1000; i++) {
		if (readw(s->mmio + 0x0204) & (1u << 15))
			break;
		udelay(10);
	}
	if (!(readw(s->mmio + 0x0204) & (1u << 15))) {
		dev_err(&s->pdev->dev, "error beacon valid\n");
		ret = -EBUSY;
	}

	/* Restore the hardware state for the next chunk. */
	writew((u16)(0x1cc) | (1u << 15), s->mmio + 0x0204); /* rsvd_boundary(460) + BCN_VALID_V1 */
	writeb(bckp_bcn, s->mmio + 0x0550);
	writeb(bckp_fwhw, s->mmio + 0x0422);
	writeb(bckp_cr1, s->mmio + 0x0101);

	return ret;
}

/* H2C packet transport (H2CQ, qsel 0x13): used for GENERAL_INFO, PHYDM_INFO, IQK. */
static int shim_send_h2c_pkt(void *ctx, const u8 *buf, u32 len)
{
	struct rtl_pci_shim *s = ctx;
	struct rtl_tx_ring_mem *r = &s->tx_rings[7];
	struct sk_buff *skb;
	dma_addr_t dma;
	unsigned long flags;
	u32 total, next;

	if (len > H2C_PKT_SIZE || !r->bd_head)
		return -EINVAL;
	total = TX_DESC_SZ + len;
	skb = dev_alloc_skb(total);
	if (!skb)
		return -ENOMEM;
	skb_put_zero(skb, TX_DESC_SZ);
	skb_put_data(skb, buf, len);
	rtl8821ce_rs_encode_tx_desc(s->rdev, skb->data, (u16)len, 0, 19, 0, 0,
				    0, 0, false, false, false, false, false,
				    false, false, 0, 0, false, 0);
	dma = dma_map_single(&s->pdev->dev, skb->data, total, DMA_TO_DEVICE);
	if (dma_mapping_error(&s->pdev->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -EIO;
	}

	spin_lock_irqsave(&s->irq_lock, flags);
	next = (r->wp + 1) % r->len;
	if (next == r->rp) {
		spin_unlock_irqrestore(&s->irq_lock, flags);
		dma_unmap_single(&s->pdev->dev, dma, total, DMA_TO_DEVICE);
		dev_kfree_skb_any(skb);
		return -ENOSPC;
	}
	rtl_fill_tx_bd(r->bd_head, r->wp, dma, total, len, false);
	r->skbs[r->wp] = skb;
	r->dma[r->wp] = dma;
	r->wp = next;
	writew((u16)r->wp, s->mmio + RTK_PCI_TXBD_IDX_H2CQ);
	spin_unlock_irqrestore(&s->irq_lock, flags);
	return 0;
}

static void rtl_program_ring_regs(struct rtl_pci_shim *s)
{
	int q, i;
	u8 ctrl3;
	u32 ctrl;

	/* Unlock TRXDMA exactly like rtw_pci_reset_buf_desc(); the
	 * RST_TRXDMA_INTF|RX_TAG_EN bits are set afterwards (rtw_pci_dma_reset). */
	ctrl3 = readb(s->mmio + RTK_PCI_CTRL + 3);
	writeb(ctrl3 | 0xf7, s->mmio + RTK_PCI_CTRL + 3);

	for (q = 0; q < TX_QUEUE_COUNT; q++) {
		struct rtl_tx_ring_mem *r = &s->tx_rings[q];
		r->wp = 0;
		r->rp = 0;
		r->stopped = false;
		if (!r->bd_head)
			continue;
		writel((u32)r->bd_dma, s->mmio + tx_desa_regs[q]);
		if (tx_num_regs[q])
			writew((u16)r->len, s->mmio + tx_num_regs[q]);
	}

	s->rx_ring.rp = 0;
	for (i = 0; i < (int)s->rx_ring.len; i++) {
		struct rtl_rx_bd *bd = (struct rtl_rx_bd *)(s->rx_ring.bd_head + i * RX_BD_SZ);
		bd->buf_size = cpu_to_le16(RX_BUF_SZ);
		bd->total_pkt_size = 0;
		bd->dma = cpu_to_le32((u32)s->rx_ring.dma[i]);
	}
	wmb();
	if (s->rx_ring.bd_head) {
		writel((u32)s->rx_ring.bd_dma, s->mmio + RTK_PCI_RXBD_DESA_MPDUQ);
		writew((u16)s->rx_ring.len, s->mmio + RTK_PCI_RXBD_NUM_MPDUQ);
	}

	/* reset read/write pointers */
	writel(0xffffffff, s->mmio + RTK_PCI_TXBD_RWPTR_CLR);
	/* reset H2C queue index in a single write (3081 WCPU) */
	writel(readl(s->mmio + RTK_PCI_TXBD_H2CQ_CSR) | BIT_CLR_H2CQ_HOST_IDX | BIT_CLR_H2CQ_HW_IDX,
	       s->mmio + RTK_PCI_TXBD_H2CQ_CSR);
	/* rtw_pci_dma_reset(): reset TRXDMA interface & enable RX tags AFTER rings */
	ctrl = readl(s->mmio + RTK_PCI_CTRL) | BIT(20) | BIT(15);
	writel(ctrl, s->mmio + RTK_PCI_CTRL);
}

static int shim_hci_setup(void *ctx)
{
	struct rtl_pci_shim *s = ctx;

	rtl_program_ring_regs(s);
	return 0;
}

static void rtl_free_rings(struct rtl_pci_shim *s)
{
	int q, i;

	for (q = 0; q < TX_QUEUE_COUNT; q++) {
		struct rtl_tx_ring_mem *r = &s->tx_rings[q];
		u32 len = r->len ? r->len : tx_ring_lens[q];
		for (i = 0; i < (int)len; i++) {
			if (r->skbs[i]) {
				dma_unmap_single(&s->pdev->dev, r->dma[i], r->skbs[i]->len, DMA_TO_DEVICE);
				dev_kfree_skb_any(r->skbs[i]);
				r->skbs[i] = NULL;
			}
		}
		if (r->bd_head) {
			dma_free_coherent(&s->pdev->dev, len * TX_BD_SZ, r->bd_head, r->bd_dma);
			r->bd_head = NULL;
		}
		r->len = 0;
	}

	for (i = 0; i < (int)s->rx_ring.len; i++) {
		if (s->rx_ring.skbs[i]) {
			dma_unmap_single(&s->pdev->dev, s->rx_ring.dma[i], RX_BUF_SZ, DMA_FROM_DEVICE);
			dev_kfree_skb_any(s->rx_ring.skbs[i]);
			s->rx_ring.skbs[i] = NULL;
		}
	}
	if (s->rx_ring.bd_head) {
		dma_free_coherent(&s->pdev->dev, s->rx_ring.len * RX_BD_SZ, s->rx_ring.bd_head, s->rx_ring.bd_dma);
		s->rx_ring.bd_head = NULL;
	}
	s->rx_ring.len = 0;
}

static int rtl_alloc_rings(struct rtl_pci_shim *s)
{
	int q, i;
	u32 len;

	for (q = 0; q < TX_QUEUE_COUNT; q++) {
		struct rtl_tx_ring_mem *r = &s->tx_rings[q];
		r->len = tx_ring_lens[q];
		r->bd_head = dma_alloc_coherent(&s->pdev->dev, r->len * TX_BD_SZ,
						&r->bd_dma, GFP_KERNEL);
		if (!r->bd_head)
			goto err;
	}

	s->rx_ring.len = RX_RING_LEN;
	len = s->rx_ring.len;
	s->rx_ring.bd_head = dma_alloc_coherent(&s->pdev->dev, len * RX_BD_SZ,
						&s->rx_ring.bd_dma, GFP_KERNEL);
	if (!s->rx_ring.bd_head)
		goto err;

	for (i = 0; i < (int)len; i++) {
		struct sk_buff *skb = dev_alloc_skb(RX_BUF_SZ);
		dma_addr_t dma;

		if (!skb)
			goto err;
		memset(skb->data, 0, RX_BUF_SZ);
		dma = dma_map_single(&s->pdev->dev, skb->data, RX_BUF_SZ, DMA_FROM_DEVICE);
		if (dma_mapping_error(&s->pdev->dev, dma)) {
			dev_kfree_skb_any(skb);
			goto err;
		}
		s->rx_ring.skbs[i] = skb;
		s->rx_ring.dma[i] = dma;
	}
	rtl_program_ring_regs(s);
	return 0;

err:
	rtl_free_rings(s);
	return -ENOMEM;
}

static void rtl_purge_tx_rings(struct rtl_pci_shim *s)
{
	int q, i;
	unsigned long flags;

	spin_lock_irqsave(&s->irq_lock, flags);
	for (q = 0; q < TX_QUEUE_COUNT; q++) {
		struct rtl_tx_ring_mem *r = &s->tx_rings[q];
		for (i = 0; i < (int)r->len; i++) {
			struct sk_buff *skb = r->skbs[i];
			if (!skb)
				continue;
			dma_unmap_single(&s->pdev->dev, r->dma[i], skb->len, DMA_TO_DEVICE);
			r->skbs[i] = NULL;
			dev_kfree_skb_any(skb);
		}
		r->wp = 0;
		r->rp = 0;
		r->stopped = false;
	}
	spin_unlock_irqrestore(&s->irq_lock, flags);
}

/* Translate a Realtek TX-descriptor rate index (w4[6:0]) into mac80211's
 * tx-status rate so iw link / station dump report the rate the hardware was
 * actually given instead of mac80211's unused control rate. */
static void rtl_fill_status_rate(struct ieee80211_tx_info *info, u8 desc_rate,
				 u8 desc_bw, bool desc_sgi, enum nl80211_band band)
{
	struct ieee80211_tx_rate *r = &info->status.rates[0];
	int i;

	for (i = 1; i < IEEE80211_TX_MAX_RATES; i++)
		info->status.rates[i].idx = -1;

	if (desc_rate <= 0x03) {
		r->idx = desc_rate;
		r->flags = 0;
	} else if (desc_rate <= 0x0b) {
		r->idx = band == NL80211_BAND_5GHZ ? desc_rate - 4 : desc_rate;
		r->flags = 0;
	} else if (desc_rate <= 0x13) {
		r->idx = desc_rate - 0x0c;
		r->flags = IEEE80211_TX_RC_MCS;
		if (desc_bw == 1)
			r->flags |= IEEE80211_TX_RC_40_MHZ_WIDTH;
		if (desc_sgi)
			r->flags |= IEEE80211_TX_RC_SHORT_GI;
	} else if (desc_rate >= 0x2c && desc_rate <= 0x35) {
		r->idx = desc_rate - 0x2c; /* Nss=1 in bits 7:4 */
		r->flags = IEEE80211_TX_RC_VHT_MCS;
		if (desc_bw == 1)
			r->flags |= IEEE80211_TX_RC_40_MHZ_WIDTH;
		else if (desc_bw == 2)
			r->flags |= IEEE80211_TX_RC_80_MHZ_WIDTH;
		if (desc_sgi)
			r->flags |= IEEE80211_TX_RC_SHORT_GI;
	} else {
		return;
	}
	r->count = 1;
}

static void rtl_reclaim_tx_ring(struct rtl_pci_shim *s, u8 q)
{
	struct rtl_tx_ring_mem *r = &s->tx_rings[q];
	u32 hw_rp;

	if (!tx_idx_regs[q] || !r->len)
		return;
	hw_rp = (readl(s->mmio + tx_idx_regs[q]) >> 16) & 0xfff;
	hw_rp %= r->len;

	while (r->rp != hw_rp) {
		struct sk_buff *skb = r->skbs[r->rp];
		if (!skb) {
			dev_warn_ratelimited(&s->pdev->dev, "tx ring %u empty at rp %u (hw %u)\n",
					     q, r->rp, hw_rp);
			r->rp = hw_rp;
			break;
		}
		dma_unmap_single(&s->pdev->dev, r->dma[r->rp], skb->len, DMA_TO_DEVICE);
		r->skbs[r->rp] = NULL;
		r->rp = (r->rp + 1) % r->len;

		if (q == 7) {
			dev_kfree_skb_any(skb);
			continue;
		}
		{
			struct ieee80211_tx_info *info;
			u32 *dw = (u32 *)skb->data;
			u8 desc_rate = (u8)(dw[4] & 0x7f);
			u8 desc_bw = (u8)((dw[5] >> 5) & 0x3);
			bool desc_sgi = !!(dw[5] & (1 << 4));

			skb_pull(skb, TX_DESC_SZ);
			info = IEEE80211_SKB_CB(skb);
			ieee80211_tx_info_clear_status(info);
			if (info->flags & IEEE80211_TX_CTL_NO_ACK) {
				info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
			} else {
				info->flags |= IEEE80211_TX_STAT_ACK;
				rtl_fill_status_rate(info, desc_rate, desc_bw, desc_sgi,
						     s->current_band);
			}
			ieee80211_tx_status_irqsafe(s->hw, skb);
		}
	}
	if (r->stopped && q < 6 && rtl_avail_desc(r->wp, r->rp, r->len) > 4) {
		ieee80211_wake_queue(s->hw, r->stopped_swq);
		r->stopped = false;
	}
}

static void rtl_enable_interrupts(struct rtl_pci_shim *s, bool exclude_rx)
{
	unsigned long flags;
	u32 mask0 = IMR0_DEFAULT & ~(exclude_rx ? IMR_ROK : 0);

	spin_lock_irqsave(&s->hwirq_lock, flags);
	writel(mask0, s->mmio + REG_HIMR0);
	writel(0, s->mmio + REG_HIMR1);
	writel(IMR3_DEFAULT, s->mmio + REG_HIMR3);
	spin_unlock_irqrestore(&s->hwirq_lock, flags);
}

static void rtl_disable_interrupts(struct rtl_pci_shim *s)
{
	unsigned long flags;

	spin_lock_irqsave(&s->hwirq_lock, flags);
	writel(0, s->mmio + REG_HIMR0);
	writel(0, s->mmio + REG_HIMR1);
	writel(0, s->mmio + REG_HIMR3);
	spin_unlock_irqrestore(&s->hwirq_lock, flags);
}

static int rtl_napi_poll(struct napi_struct *napi, int budget)
{
	struct rtl_pci_shim *s = container_of(napi, struct rtl_pci_shim, napi);
	struct rtl_rx_ring_mem *ring = &s->rx_ring;
	u32 hw_idx = (readl(s->mmio + RTK_PCI_RXBD_IDX_MPDUQ) >> 16) & 0xfff;
	u32 count, done = 0;

	if (!ring->len) {
		napi_complete_done(napi, 0);
		rtl_enable_interrupts(s, false);
		return 0;
	}
	hw_idx %= ring->len;
	if (hw_idx >= ring->rp)
		count = hw_idx - ring->rp;
	else
		count = ring->len - (ring->rp - hw_idx);
	if (count > (u32)budget)
		count = budget;

	while (done < count) {
		u32 idx = ring->rp;
		struct sk_buff *skb = ring->skbs[idx];
		u16 pkt_len = 0, pay_off = 0;
		bool is_c2h = false, crc_err = false, decrypted = false;
		s8 signal_dbm = -65;
		u8 rx_rate = 0, rx_bw = 0;

		dma_sync_single_for_cpu(&s->pdev->dev, ring->dma[idx], RX_BUF_SZ, DMA_FROM_DEVICE);
		s->dbg_rx_desc++;
		if (rtl8821ce_rs_decode_rx_desc(s->rdev, skb->data, &pkt_len, &pay_off,
						&is_c2h, &crc_err, &signal_dbm,
						&rx_rate, &rx_bw, &decrypted) == 0) {
			if ((u32)pay_off + pkt_len > RX_BUF_SZ)
				s->dbg_rx_oob++;
			else if (crc_err)
				s->dbg_rx_crc++;
			else if (is_c2h)
				s->dbg_rx_c2h++;
			else {
				s->dbg_rx_ok++;
				s->wd_rx_bytes += pkt_len;
				s->last_rx_rate = rx_rate;
			}
			if (!crc_err && !is_c2h && pkt_len >= 24 &&
			    (u32)pay_off + 24 <= RX_BUF_SZ) {
				struct ieee80211_hdr *h = (struct ieee80211_hdr *)(skb->data + pay_off);
				bool from_bss = false;

				if (s->bssid_valid) {
					if (ieee80211_is_mgmt(h->frame_control))
						from_bss = ether_addr_equal(h->addr3, s->bssid) ||
							   ether_addr_equal(h->addr2, s->bssid);
					else
						from_bss = ether_addr_equal(h->addr2, s->bssid) ||
							   ether_addr_equal(h->addr3, s->bssid);
				}
				signal_dbm = rtl8821ce_rs_filter_rssi(s->rdev, signal_dbm, from_bss);
			}
		}
		if (rtw_debug && !crc_err && !is_c2h && (s->dbg_rx_ok % 250) == 0 &&
		    pkt_len >= 24 && (u32)pay_off + 16 <= RX_BUF_SZ) {
			u32 *drv = (u32 *)(skb->data + 24);
			s8 *b = (s8 *)(drv + 4);

			if ((drv[0] & 0x0f) == 1)
				dev_info(&s->pdev->dev,
					 "dbg rxs: sig=%d rate=%02x evm=%d,%d,%d,%d cfo=%d,%d,%d,%d snr=%d,%d,%d,%d\n",
					 signal_dbm, rx_rate, b[0], b[1], b[2], b[3],
					 b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11]);
		}
		if (rtw_debug && s->dbg_rx_logged < 24) {
			u32 *dw = (u32 *)skb->data;
			u32 *drv = (u32 *)(skb->data + 24);
			u8 hdr[12] = {0};
			if ((u32)pay_off + 12 <= RX_BUF_SZ)
				memcpy(hdr, skb->data + pay_off, 12);
			s->dbg_rx_logged++;
			dev_info(&s->pdev->dev,
				 "dbg rxd#%u idx=%u raw=%08x,%08x,%08x,%08x,%08x,%08x len=%u off=%u c2h=%d crc=%d dec=%d sig=%d rate=%02x bw=%u drv=%08x,%08x,%08x,%08x hdr=%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
				 s->dbg_rx_logged, idx, dw[0], dw[1], dw[2], dw[3], dw[4], dw[5],
				 pkt_len, pay_off, is_c2h, crc_err, decrypted, signal_dbm,
				 rx_rate, rx_bw, drv[0], drv[1], drv[2], drv[3],
				 hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], hdr[5],
				 hdr[6], hdr[7], hdr[8], hdr[9], hdr[10], hdr[11]);
		}
		if (!crc_err && (u32)pay_off + pkt_len <= RX_BUF_SZ) {
			if (is_c2h) {
				rtl8821ce_rs_handle_c2h(s->rdev, skb->data + pay_off, pkt_len);
			} else {
				struct sk_buff *rx_skb = dev_alloc_skb(pkt_len);
				if (rx_skb) {
					struct ieee80211_rx_status *status = IEEE80211_SKB_RXCB(rx_skb);
					skb_put_data(rx_skb, skb->data + pay_off, pkt_len);
					memset(status, 0, sizeof(*status));
					status->signal = signal_dbm;
					status->band = s->current_band;
					status->freq = s->hw->conf.chandef.chan ?
						s->hw->conf.chandef.chan->center_freq : 2412;
					if (decrypted)
						status->flag |= RX_FLAG_DECRYPTED;
					if (rx_rate >= 0x2c) {
						status->encoding = RX_ENC_VHT;
						status->nss = 1;
						status->rate_idx = (rx_rate - 0x2c) % 10;
					} else if (rx_rate >= 0x0c) {
						status->encoding = RX_ENC_HT;
						status->rate_idx = rx_rate - 0x0c;
					} else if (s->current_band == NL80211_BAND_5GHZ && rx_rate >= 4) {
						status->rate_idx = rx_rate - 4;
					} else {
						status->rate_idx = rx_rate;
					}
					status->bw = rx_bw == 2 ? RATE_INFO_BW_80 :
						     (rx_bw == 1 ? RATE_INFO_BW_40 : RATE_INFO_BW_20);
					ieee80211_rx_napi(s->hw, NULL, rx_skb, napi);
				}
			}
		}

		dma_sync_single_for_device(&s->pdev->dev, ring->dma[idx], RX_BUF_SZ, DMA_FROM_DEVICE);
		{
			struct rtl_rx_bd *bd = (struct rtl_rx_bd *)(ring->bd_head + idx * RX_BD_SZ);
			bd->buf_size = cpu_to_le16(RX_BUF_SZ);
			bd->total_pkt_size = 0;
			bd->dma = cpu_to_le32((u32)ring->dma[idx]);
		}
		ring->rp = (idx + 1) % ring->len;
		done++;
	}
	wmb();
	writew((u16)ring->rp, s->mmio + RTK_PCI_RXBD_IDX_MPDUQ);

	s->dbg_napi_calls++;
	if (done && s->running) {
		rtl8821ce_rs_on_traffic(s->rdev);
		rtl_touch_activity(s);
	}
	if (done < count || done < (u32)budget) {
		if (napi_complete_done(napi, done))
			rtl_enable_interrupts(s, false);
	}
	return done;
}

static irqreturn_t rtl_shim_irq_hard(int irq, void *dev_id)
{
	struct rtl_pci_shim *s = dev_id;
	u32 h0 = readl(s->mmio + REG_HISR0);
	u32 h1 = readl(s->mmio + REG_HISR1);
	u32 h3 = readl(s->mmio + REG_HISR3);

	s->dbg_irq_hard++;
	s->dbg_last_hisr0 = h0; s->dbg_last_hisr1 = h1; s->dbg_last_hisr3 = h3;
	if (!(h0 | h1 | h3)) {
		s->dbg_irq_none++;
		return IRQ_NONE;
	}
	rtl_disable_interrupts(s);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t rtl_shim_irq_thread(int irq, void *dev_id)
{
	struct rtl_pci_shim *s = dev_id;
	unsigned long flags;
	u32 h0, h1, h3;
	bool rx = false;

	s->dbg_irq_thread++;
	spin_lock_irqsave(&s->irq_lock, flags);
	h0 = readl(s->mmio + REG_HISR0) & IMR0_DEFAULT;
	h1 = readl(s->mmio + REG_HISR1);
	h3 = readl(s->mmio + REG_HISR3) & IMR3_DEFAULT;
	writel(h0, s->mmio + REG_HISR0);
	writel(h1, s->mmio + REG_HISR1);
	writel(h3, s->mmio + REG_HISR3);

	if (h3 & IMR_H2CDOK)
		rtl_reclaim_tx_ring(s, 7);
	if (h0 & IMR_BKDOK)   rtl_reclaim_tx_ring(s, 0);
	if (h0 & IMR_BEDOK)   rtl_reclaim_tx_ring(s, 1);
	if (h0 & IMR_VIDOK)   rtl_reclaim_tx_ring(s, 2);
	if (h0 & IMR_VODOK)   rtl_reclaim_tx_ring(s, 3);
	if (h0 & IMR_MGNTDOK) rtl_reclaim_tx_ring(s, 4);
	if (h0 & IMR_HIGHDOK) rtl_reclaim_tx_ring(s, 5);

	rx = !!(h0 & (IMR_ROK | IMR_RDU));
	if (s->running)
		rtl_enable_interrupts(s, rx);
	spin_unlock_irqrestore(&s->irq_lock, flags);

	if (rx && s->napi_started)
		napi_schedule(&s->napi);
	if (s->running)
		rtl8821ce_rs_handle_irq(s->rdev, h0, h1);
	return IRQ_HANDLED;
}

static void rtl_watchdog_cb(struct work_struct *work)
{
	struct rtl_pci_shim *s = container_of(to_delayed_work(work),
					      struct rtl_pci_shim, watchdog_work);
	if (!s->running)
		return;
	if (rtw_dump_regs && s->associated && !s->dbg_regs_dumped) {
		s->dbg_regs_dumped = 1;
		rtl_dump_all_regs(s);
	}
	if (!s->scanning) {
		u16 tx_tp = (u16)((s->wd_tx_bytes >> 18) & 0x3ff);
		u16 rx_tp = (u16)((s->wd_rx_bytes >> 18) & 0x3ff);
		u8 tx_rate = s->sta_connected ? s->sta_top_rate :
			     (s->current_band == NL80211_BAND_2GHZ ? 0x00 : 0x04);

		rtl8821ce_rs_set_phy_stats(s->rdev, tx_tp, rx_tp, tx_rate,
					   s->last_rx_rate, s->last_rx_evm);
		rtl8821ce_rs_watchdog(s->rdev, s->associated, 50);
	}
	s->wd_tx_bytes = 0;
	s->wd_rx_bytes = 0;
	if (rtw_debug) {
		dev_info(&s->pdev->dev,
			 "dbg: tx=%u norun=%u cow=%u maperr=%u full=%u kick=%u data=%u agg=%u | irq=%u/%u none=%u hisr=%08x/%08x/%08x | napi=%u start=%u stop=%u scan=%u/%u cfg=%u | CR=%02x HIMR0=%08x HISR0=%08x PCI_CTRL=%08x\n",
			 s->dbg_tx_calls, s->dbg_tx_no_run, s->dbg_tx_cow_fail,
			 s->dbg_tx_map_err, s->dbg_tx_full, s->dbg_tx_kicked,
			 s->dbg_tx_data, s->dbg_tx_agg,
			 s->dbg_irq_hard, s->dbg_irq_thread, s->dbg_irq_none,
			 s->dbg_last_hisr0, s->dbg_last_hisr1, s->dbg_last_hisr3,
			 s->dbg_napi_calls, s->dbg_start_calls, s->dbg_stop_calls,
			 s->dbg_scan_start, s->dbg_scan_done, s->dbg_cfg_calls,
			 readb(s->mmio + 0x0100), readl(s->mmio + REG_HIMR0),
			 readl(s->mmio + REG_HISR0), readl(s->mmio + RTK_PCI_CTRL));
		dev_info(&s->pdev->dev,
			 "dbg idx: MGMT=%08x BE=%08x BK=%08x VO=%08x VI=%08x H2C=%08x | desa MGMT=%08x BE=%08x RX=%08x | num MGMT=%04x BE=%04x RX=%04x | bd0=%08x,%08x,%08x,%08x\n",
			 readl(s->mmio + RTK_PCI_TXBD_IDX_MGMTQ), readl(s->mmio + RTK_PCI_TXBD_IDX_BEQ),
			 readl(s->mmio + RTK_PCI_TXBD_IDX_BKQ), readl(s->mmio + RTK_PCI_TXBD_IDX_VOQ),
			 readl(s->mmio + RTK_PCI_TXBD_IDX_VIQ), readl(s->mmio + RTK_PCI_TXBD_IDX_H2CQ),
			 readl(s->mmio + RTK_PCI_TXBD_DESA_MGMTQ), readl(s->mmio + RTK_PCI_TXBD_DESA_BEQ),
			 readl(s->mmio + RTK_PCI_RXBD_DESA_MPDUQ),
			 readw(s->mmio + RTK_PCI_TXBD_NUM_MGMTQ), readw(s->mmio + RTK_PCI_TXBD_NUM_BEQ),
			 readw(s->mmio + RTK_PCI_RXBD_NUM_MPDUQ),
			 s->tx_rings[4].bd_head ? ((u32 *)s->tx_rings[4].bd_head)[0] : 0,
			 s->tx_rings[4].bd_head ? ((u32 *)s->tx_rings[4].bd_head)[1] : 0,
			 s->tx_rings[4].bd_head ? ((u32 *)s->tx_rings[4].bd_head)[2] : 0,
			 s->tx_rings[4].bd_head ? ((u32 *)s->tx_rings[4].bd_head)[3] : 0);
		dev_info(&s->pdev->dev,
			 "dbg rx: RXBD_IDX=%08x RCR=%08x RXFLTMAP=%04x/%04x/%04x RXBD0=%08x RX_tail_BD=%08x RXFF=%08x/%08x RXPKT=%08x CCA=%08x/%08x/%08x\n",
			 readl(s->mmio + RTK_PCI_RXBD_IDX_MPDUQ), readl(s->mmio + 0x0608),
			 readw(s->mmio + 0x06a0), readw(s->mmio + 0x06a2), readw(s->mmio + 0x06a4),
			 s->rx_ring.bd_head ? ((u32 *)s->rx_ring.bd_head)[0] : 0,
			 s->rx_ring.bd_head ? ((u32 *)s->rx_ring.bd_head)[2] : 0,
			 readl(s->mmio + 0x1118), readl(s->mmio + 0x111c), readl(s->mmio + 0x02b0),
			 readl(s->mmio + 0x0f04), readl(s->mmio + 0x0f08), readl(s->mmio + 0x0f10));
		{
			u32 crc = rtl8821ce_rs_get_crc_stats(s->rdev);

			dev_info(&s->pdev->dev,
				 "dbg rxstat: desc=%u c2h=%u crc=%u oob=%u ok=%u logged=%u hw_crc_ok=%u hw_crc_err=%u\n",
				 s->dbg_rx_desc, s->dbg_rx_c2h, s->dbg_rx_crc, s->dbg_rx_oob,
				 s->dbg_rx_ok, s->dbg_rx_logged, crc & 0xffff, crc >> 16);
		}
		dev_info(&s->pdev->dev,
			 "dbg bb: ENTXCCK=%08x ENRXCCA=%08x RFECTL=%08x RFE8=%08x RXPSEL=%08x RF18=%05x RF00=%05x RF64=%05x RFDF=%05x RF01=%05x A9C=%08x C50=%08x C60=%08x A08=%08x AA8=%08x 1B00=%08x 1B04=%08x D0C=%08x D10=%08x D14=%08x D18=%08x D1C=%08x BF0=%08x\n",
			 readl(s->mmio + 0x0a80), readl(s->mmio + 0x0a84),
			 readl(s->mmio + 0x0cb8), readl(s->mmio + 0x0cb4),
			 readl(s->mmio + 0x0808),
			 readl(s->mmio + 0x2860) & 0xfffff,
			 readl(s->mmio + 0x2800) & 0xfffff,
			 readl(s->mmio + 0x2990) & 0xfffff,
			 readl(s->mmio + 0x2b7c) & 0xfffff,
			 readl(s->mmio + 0x2804) & 0xfffff,
			 readl(s->mmio + 0x0a9c), readl(s->mmio + 0x0c50),
			 readl(s->mmio + 0x0c60), readl(s->mmio + 0x0a08),
			 readl(s->mmio + 0x0aa8), readl(s->mmio + 0x1b00),
			 readl(s->mmio + 0x1b04),
			 readl(s->mmio + 0x0d0c), readl(s->mmio + 0x0d10),
			 readl(s->mmio + 0x0d14), readl(s->mmio + 0x0d18),
			 readl(s->mmio + 0x0d1c), readl(s->mmio + 0x1bf0));
		{
			u32 lte_raw = readl(s->mmio + 0x1700);
			u32 lte_tmp;
			writel(0x800f0038, s->mmio + 0x1700);
			lte_tmp = readl(s->mmio + 0x1708);
			dev_info(&s->pdev->dev,
				 "dbg coex: SDIO=%08x BTINFO=%04x TBL0=%08x TBL1=%08x TBLH=%08x LTE1700=%08x LTE38=%08x\n",
				 readl(s->mmio + 0x0070), readw(s->mmio + 0x00aa),
				 readl(s->mmio + 0x06c0), readl(s->mmio + 0x06c4),
				 readl(s->mmio + 0x06cc), lte_raw, lte_tmp);
		}
	}
	schedule_delayed_work(&s->watchdog_work, msecs_to_jiffies(2000));
}

static void rtl_touch_activity(struct rtl_pci_shim *s)
{
	s->last_activity = jiffies;
	if (s->ps_enabled && !rtw_disable_lps && !delayed_work_pending(&s->lps_work))
		mod_delayed_work(system_wq, &s->lps_work, msecs_to_jiffies(200));
}

static void rtl_lps_work(struct work_struct *work)
{
	struct rtl_pci_shim *s = container_of(to_delayed_work(work),
					      struct rtl_pci_shim, lps_work);
	unsigned long due;

	if (!s->running || rtw_disable_lps || !s->ps_enabled)
		return;
	due = s->last_activity + msecs_to_jiffies(200);
	if (time_before(jiffies, due)) {
		mod_delayed_work(system_wq, &s->lps_work, due - jiffies);
		return;
	}
	rtl8821ce_rs_set_lps(s->rdev, true, 2);
}

static void rtl_note_activity(struct rtl_pci_shim *s)
{
	if (!s->running)
		return;
	rtl8821ce_rs_on_traffic(s->rdev);
	rtl_touch_activity(s);
}

static void rtl_wait_tx_idle(struct rtl_pci_shim *s, u32 timeout_ms)
{
	int i, q;
	unsigned long flags;

	for (i = 0; i < (int)timeout_ms; i++) {
		bool busy = false;
		spin_lock_irqsave(&s->irq_lock, flags);
		for (q = 0; q < 6; q++) {
			if (s->tx_rings[q].wp != s->tx_rings[q].rp) {
				busy = true;
				break;
			}
		}
		spin_unlock_irqrestore(&s->irq_lock, flags);
		if (!busy)
			return;
		msleep(1);
	}
}


static void rtl_apply_all_edca(struct rtl_pci_shim *s);

/* ---- mac80211_ops ------------------------------------------------------- */
static int rtl_ops_start(struct ieee80211_hw *hw)
{
	struct rtl_pci_shim *s = hw->priv;
	int ret;

	s->dbg_start_calls++;
	s->scanning = false;
	ret = rtl8821ce_rs_start(s->rdev);
	if (ret)
		return ret;

	/* Firmware download used the BCNQ rsvd page; release it and reprogram all
	 * rings/DMA bits now that MAC power-up + firmware are complete. */
	rtl_release_rsvd_page(s);
	rtl_program_ring_regs(s);

	s->running = true;
	napi_enable(&s->napi);
	s->napi_started = true;
	rtl_enable_interrupts(s, false);
	rtl8821ce_rs_send_fw_info(s->rdev);
	if (s->vif_mac_valid)
		rtl8821ce_rs_set_mac_addr(s->rdev, s->vif_mac);

	if (s->has_channel)
		rtl8821ce_rs_set_channel(s->rdev, s->current_center_ch,
					 s->current_bw, s->current_primary_idx);
	rtl8821ce_rs_set_rx_filter(s->rdev, s->filter_promisc, s->filter_allmulti,
				   s->filter_fcsfail, s->filter_control,
				   s->filter_bcn_promisc);
	if (rtw_rx_debug) {
		u32 rcr = readl(s->mmio + 0x0608) | 1; /* BIT_AAP */
		rcr &= ~0xc0; /* no CBSSID check */
		writel(rcr, s->mmio + 0x0608);
		writew(0xffff, s->mmio + 0x06a2);
		dev_info(&s->pdev->dev, "rx_debug: RCR=%08x RXFLTMAP1=%04x\n",
			 readl(s->mmio + 0x0608), readw(s->mmio + 0x06a2));
	}
	if (s->bssid_valid && s->associated)
		rtl8821ce_rs_set_bssid(s->rdev, s->bssid);
	rtl8821ce_rs_set_assoc(s->rdev, s->associated, s->aid);
	rtl_apply_all_edca(s);
	if (s->sta_valid)
		rtl8821ce_rs_sta_notify(s->rdev, 0, s->sta_connected, s->sta_rate_id,
					s->sta_bw, s->sta_sgi, s->sta_ldpc,
					s->sta_vht_en, s->sta_ra_mask);

	schedule_delayed_work(&s->watchdog_work, msecs_to_jiffies(2000));
	if (s->ps_enabled && !rtw_disable_lps)
		mod_delayed_work(system_wq, &s->lps_work, msecs_to_jiffies(100));
	return 0;
}

static void rtl_ops_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct rtl_pci_shim *s = hw->priv;

	(void)suspend;
	s->dbg_stop_calls++;
	s->running = false;
	s->scanning = false;
	tasklet_kill(&s->tx_tasklet);
	{
		unsigned long flags;
		struct rtl_txq *q, *tmp;

		spin_lock_irqsave(&s->txq_lock, flags);
		list_for_each_entry_safe(q, tmp, &s->txqs, list) {
			list_del_init(&q->list);
			q->queued = false;
		}
		spin_unlock_irqrestore(&s->txq_lock, flags);
	}
	cancel_delayed_work_sync(&s->watchdog_work);
	cancel_delayed_work_sync(&s->lps_work);
	rtl_disable_interrupts(s);
	synchronize_irq(pci_irq_vector(s->pdev, 0));
	if (s->napi_started) {
		napi_synchronize(&s->napi);
		napi_disable(&s->napi);
		s->napi_started = false;
	}
	/* Stop MAC/DMA first so the hardware no longer fetches ring descriptors,
	 * then return still-mapped TX skbs and release the reserved page. */
	rtl8821ce_rs_stop(s->rdev);
	rtl_purge_tx_rings(s);
	rtl_release_rsvd_page(s);
}

static int rtl_ops_add_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct rtl_pci_shim *s = hw->priv;
	if (vif->type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;
	s->vif = vif;
	ether_addr_copy(s->vif_mac, vif->addr);
	s->vif_mac_valid = true;
	rtl_txq_init_one(vif->txq);
	if (s->running)
		rtl8821ce_rs_set_mac_addr(s->rdev, s->vif_mac);
	return 0;
}

static void rtl_ops_remove_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct rtl_pci_shim *s = hw->priv;
	rtl_txq_cleanup_one(s, vif->txq);
	s->associated = false;
	s->bssid_valid = false;
	if (s->running)
		rtl8821ce_rs_set_assoc(s->rdev, false, 0);
}

static u8 rtl_ac_to_hwq(u16 ac, bool is_mgmt)
{
	if (is_mgmt)
		return 4; /* MGMT */
	switch (ac) {
	case IEEE80211_AC_VO: return 3;
	case IEEE80211_AC_VI: return 2;
	case IEEE80211_AC_BK: return 0;
	case IEEE80211_AC_BE:
	default:              return 1;
	}
}

static void rtl_pick_rates(struct rtl_pci_shim *s, bool use_rate, bool bmc,
			   u8 *rate_id, u8 *rate_idx, u8 *bw,
			   bool *sgi, bool *ldpc, bool *stbc)
{
	bool band2g = s->current_band == NL80211_BAND_2GHZ;

	*sgi = false;
	*ldpc = false;
	*stbc = false;
	*bw = 0;
	if (use_rate) {
		*rate_id = band2g ? 8 : 7;
		*rate_idx = band2g ? 0x00 : 0x04;
		return;
	}
	if (bmc || !s->sta_valid) {
		*rate_id = 6;
		*rate_idx = 0x04;
		return;
	}
	*rate_id = s->sta_rate_id;
	*rate_idx = s->sta_top_rate;
	*bw = s->sta_bw;
	*sgi = s->sta_sgi;
	*ldpc = s->sta_ldpc;
	*stbc = s->sta_stbc;
}

static void rtl_xmit_skb(struct rtl_pci_shim *s, struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr;
	struct ieee80211_tx_info *info;
	struct rtl_tx_ring_mem *r;
	unsigned long flags;
	__le16 fc;
	bool is_mgmt, use_rate, bmc, use_rts, agg_en;
	u16 swq, pkt_len;
	u8 q, qsel, sec_type = 0, rate_id, rate_idx, bw;
	u8 ampdu_density = 0, ampdu_factor = 0;
	bool sgi = false, ldpc = false, stbc = false;
	u16 seq = 0;
	u32 next;
	dma_addr_t dma;

	s->dbg_tx_calls++;
	if (!s->running) {
		s->dbg_tx_no_run++;
		ieee80211_free_txskb(s->hw, skb);
		return;
	}
	rtl_note_activity(s);

	if (skb_cow_head(skb, TX_DESC_SZ) < 0) {
		s->dbg_tx_cow_fail++;
		ieee80211_free_txskb(s->hw, skb);
		return;
	}
	hdr = (struct ieee80211_hdr *)skb->data;
	info = IEEE80211_SKB_CB(skb);
	fc = hdr->frame_control;
	is_mgmt = ieee80211_is_mgmt(fc);
	use_rate = is_mgmt || ieee80211_is_nullfunc(fc);
	swq = skb_get_queue_mapping(skb);
	if (swq >= IEEE80211_NUM_ACS)
		swq = 0;
	q = rtl_ac_to_hwq(swq, is_mgmt);
	pkt_len = (u16)skb->len;
	bmc = is_broadcast_ether_addr(hdr->addr1) || is_multicast_ether_addr(hdr->addr1);

	if (info->control.hw_key) {
		switch (info->control.hw_key->cipher) {
		case WLAN_CIPHER_SUITE_WEP40:
		case WLAN_CIPHER_SUITE_WEP104:
		case WLAN_CIPHER_SUITE_TKIP:
			sec_type = 1;
			break;
		case WLAN_CIPHER_SUITE_CCMP:
			sec_type = 3;
			break;
		default:
			break;
		}
	}
	use_rts = !is_mgmt && (info->control.use_rts ||
			      (s->rts_threshold != (u32)-1 && pkt_len > s->rts_threshold));
	rtl_pick_rates(s, use_rate, bmc, &rate_id, &rate_idx, &bw, &sgi, &ldpc, &stbc);
	agg_en = !use_rate && !bmc && s->sta_valid && s->sta_connected &&
		 !!(info->flags & IEEE80211_TX_CTL_AMPDU);
	if (!use_rate) {
		s->dbg_tx_data++;
		if (!bmc)
			s->wd_tx_bytes += pkt_len;
	}
	if (agg_en)
		s->dbg_tx_agg++;
	if (agg_en) {
		ampdu_density = s->sta_ampdu_density;
		ampdu_factor = s->sta_ampdu_factor;
	}
	if (!use_rate)
		seq = (le16_to_cpu(hdr->seq_ctrl) & IEEE80211_SCTL_SEQ) >> 4;
	qsel = is_mgmt ? 18 : (u8)(skb->priority & 0x0f);

	skb_push(skb, TX_DESC_SZ);
	memset(skb->data, 0, TX_DESC_SZ);
	rtl8821ce_rs_encode_tx_desc(s->rdev, skb->data, pkt_len, 0, qsel, rate_id,
				    sec_type, rate_idx, bw, sgi, ldpc, stbc, agg_en,
				    use_rate, use_rts, bmc, ampdu_density, ampdu_factor,
				    use_rate, seq);
	if (rtw_debug && (use_rate ? s->dbg_desc_dumped < 3 : s->dbg_desc_dumped >= 3 && s->dbg_desc_dumped < 6)) {
		u32 *dw = (u32 *)skb->data;
		s->dbg_desc_dumped++;
		dev_info(&s->pdev->dev,
			 "dbg txdesc#%u q=%u qsel=%u rate_id=%u rate=%02x->%02x len=%u agg=%d: w0=%08x w1=%08x w2=%08x w3=%08x w4=%08x w5=%08x w7=%08x w8=%08x\n",
			 s->dbg_desc_dumped, q, qsel, rate_id, rate_idx, use_rate, pkt_len, agg_en,
			 dw[0], dw[1], dw[2], dw[3], dw[4], dw[5], dw[7], dw[8]);
	}

	dma = dma_map_single(&s->pdev->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(&s->pdev->dev, dma)) {
		s->dbg_tx_map_err++;
		ieee80211_free_txskb(s->hw, skb);
		return;
	}

	spin_lock_irqsave(&s->irq_lock, flags);
	r = &s->tx_rings[q];
	next = (r->wp + 1) % r->len;
	if (next == r->rp) {
		s->dbg_tx_full++;
		if (!r->stopped) {
			r->stopped = true;
			r->stopped_swq = swq;
			ieee80211_stop_queue(s->hw, swq);
		}
		spin_unlock_irqrestore(&s->irq_lock, flags);
		dma_unmap_single(&s->pdev->dev, dma, skb->len, DMA_TO_DEVICE);
		ieee80211_free_txskb(s->hw, skb);
		return;
	}
	rtl_fill_tx_bd(r->bd_head, r->wp, dma, skb->len, pkt_len, false);
	r->skbs[r->wp] = skb;
	r->dma[r->wp] = dma;
	r->wp = next;
	if (!r->stopped && rtl_avail_desc(r->wp, r->rp, r->len) < 2) {
		r->stopped = true;
		r->stopped_swq = swq;
		ieee80211_stop_queue(s->hw, swq);
	}
	wmb();
	writew((u16)r->wp, s->mmio + tx_idx_regs[q]);
	s->dbg_tx_kicked++;
	spin_unlock_irqrestore(&s->irq_lock, flags);
}

/* Legacy-path fallback required by ieee80211_alloc_hw_nm(); mac80211 uses the
 * TXQ path (wake_tx_queue != ieee80211_handle_wake_tx_queue) at runtime. */
static void rtl_ops_tx(struct ieee80211_hw *hw, struct ieee80211_tx_control *control,
		       struct sk_buff *skb)
{
	struct rtl_pci_shim *s = hw->priv;

	(void)control;
	rtl_xmit_skb(s, skb);
}

static inline struct ieee80211_txq *rtl_txq_from_priv(struct rtl_txq *q)
{
	void *p = q;

	return container_of(p, struct ieee80211_txq, drv_priv);
}

static void rtl_txq_init_one(struct ieee80211_txq *txq)
{
	struct rtl_txq *q;

	if (!txq)
		return;
	q = (struct rtl_txq *)txq->drv_priv;
	INIT_LIST_HEAD(&q->list);
	q->flags = 0;
	q->queued = false;
	q->ba_requested = false;
}

static void rtl_txq_cleanup_one(struct rtl_pci_shim *s, struct ieee80211_txq *txq)
{
	struct rtl_txq *q;
	unsigned long flags;

	if (!txq)
		return;
	q = (struct rtl_txq *)txq->drv_priv;
	spin_lock_irqsave(&s->txq_lock, flags);
	if (!list_empty(&q->list))
		list_del_init(&q->list);
	q->queued = false;
	spin_unlock_irqrestore(&s->txq_lock, flags);
}

static void rtl_txq_set_ampdu(struct ieee80211_sta *sta, u16 tid, bool on)
{
	struct ieee80211_txq *txq;
	struct rtl_txq *q;

	if (!sta || tid >= IEEE80211_NUM_TIDS)
		return;
	txq = READ_ONCE(sta->txq[tid]);
	if (!txq)
		return;
	q = (struct rtl_txq *)txq->drv_priv;
	if (on)
		q->flags |= BIT(RTL_TXQ_FLAG_AMPDU);
	else
		q->flags &= ~(BIT(RTL_TXQ_FLAG_AMPDU) | BIT(RTL_TXQ_FLAG_BLOCK_BA));
}

/* HAS_RATE_CONTROL means mac80211's rate control never starts ADDBA for us;
 * this worker calls ieee80211_start_tx_ba_session() for pending TXQs. */
static void rtl_txq_ba_work(struct work_struct *work)
{
	struct rtl_pci_shim *s = container_of(work, struct rtl_pci_shim, ba_work);
	struct ieee80211_sta *sta;
	unsigned long flags;
	int tid;

	rcu_read_lock();
	spin_lock_irqsave(&s->txq_lock, flags);
	sta = s->sta;
	spin_unlock_irqrestore(&s->txq_lock, flags);
	if (!sta || !s->running) {
		rcu_read_unlock();
		return;
	}
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = READ_ONCE(sta->txq[tid]);
		struct rtl_txq *q;
		int ret;

		if (!txq)
			continue;
		q = (struct rtl_txq *)txq->drv_priv;
		if (!q->ba_requested)
			continue;
		q->ba_requested = false;
		if (q->flags & (BIT(RTL_TXQ_FLAG_AMPDU) | BIT(RTL_TXQ_FLAG_BLOCK_BA)))
			continue;
		ret = ieee80211_start_tx_ba_session(sta, tid, 0);
		if (ret)
			q->flags |= BIT(RTL_TXQ_FLAG_BLOCK_BA);
	}
	rcu_read_unlock();
}

static void rtl_txq_prepare(struct rtl_pci_shim *s, struct rtl_txq *q,
			    struct ieee80211_txq *txq, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;

	if (!txq->sta)
		return;
	if (q->flags & BIT(RTL_TXQ_FLAG_AMPDU)) {
		if (!ieee80211_is_mgmt(fc) && !ieee80211_is_nullfunc(fc))
			info->flags |= IEEE80211_TX_CTL_AMPDU;
		return;
	}
	if (q->flags & BIT(RTL_TXQ_FLAG_BLOCK_BA))
		return;
	if (skb_get_queue_mapping(skb) == IEEE80211_AC_VO)
		return;
	if (skb->protocol == cpu_to_be16(ETH_P_PAE))
		return;
	if (q->ba_requested)
		return;
	q->ba_requested = true;
	ieee80211_queue_work(s->hw, &s->ba_work);
}

static void rtl_tx_tasklet_fn(struct tasklet_struct *t)
{
	struct rtl_pci_shim *s = container_of(t, struct rtl_pci_shim, tx_tasklet);
	struct list_head local;
	struct rtl_txq *q;
	unsigned long flags;

	INIT_LIST_HEAD(&local);
	spin_lock_irqsave(&s->txq_lock, flags);
	list_splice_init(&s->txqs, &local);
	list_for_each_entry(q, &local, list)
		q->queued = false;
	spin_unlock_irqrestore(&s->txq_lock, flags);

	while (!list_empty(&local)) {
		struct ieee80211_txq *txq;
		unsigned long frames = 0, i;

		q = list_first_entry(&local, struct rtl_txq, list);
		list_del_init(&q->list);
		txq = rtl_txq_from_priv(q);
		if (!s->running)
			continue;
		ieee80211_txq_get_depth(txq, &frames, NULL);
		if (!frames)
			continue;
		rcu_read_lock();
		for (i = 0; i < frames; i++) {
			struct sk_buff *skb = ieee80211_tx_dequeue(s->hw, txq);

			if (!skb)
				break;
			rtl_txq_prepare(s, q, txq, skb);
			rtl_xmit_skb(s, skb);
		}
		rcu_read_unlock();
	}
}

static void rtl_ops_wake_tx_queue(struct ieee80211_hw *hw, struct ieee80211_txq *txq)
{
	struct rtl_pci_shim *s = hw->priv;
	struct rtl_txq *q;
	unsigned long flags;

	if (!txq || !s->running)
		return;
	q = (struct rtl_txq *)txq->drv_priv;
	spin_lock_irqsave(&s->txq_lock, flags);
	if (!q->queued) {
		q->queued = true;
		list_add_tail(&q->list, &s->txqs);
	}
	spin_unlock_irqrestore(&s->txq_lock, flags);
	tasklet_schedule(&s->tx_tasklet);
}

static void rtl_dump_all_regs(struct rtl_pci_shim *s)
{
	u32 base, off;
	int i;

	for (base = 0; base < 0x2000; base += 0x100) {
		if (base >= 0x1200 && base < 0x1800)
			continue;
		for (off = 0; off < 0x100; off += 0x40) {
			char buf[256];
			int n = 0;

			n += snprintf(buf + n, sizeof(buf) - n, "regdump %04x:", base + off);
			for (i = 0; i < 16; i++) {
				u32 v = readl(s->mmio + base + off + i * 4);
				n += snprintf(buf + n, sizeof(buf) - n, " %08x", v);
			}
			dev_info(&s->pdev->dev, "%s\n", buf);
		}
	}
}

static int rtl_ops_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct rtl_pci_shim *s = hw->priv;

	(void)radio_idx;
	s->dbg_cfg_calls++;
	if (changed & IEEE80211_CONF_CHANGE_CHANNEL) {
		struct cfg80211_chan_def *chandef = &hw->conf.chandef;
		struct ieee80211_channel *chan = chandef->chan;
		u32 primary_freq, center_freq;
		u8 primary, center, bw = 0, pri = 0;

		if (!chan)
			return -EINVAL;
		primary = chan->hw_value;
		primary_freq = chan->center_freq;
		center_freq = chandef->center_freq1;
		center = primary;
		switch (chandef->width) {
		case NL80211_CHAN_WIDTH_20_NOHT:
		case NL80211_CHAN_WIDTH_20:
			bw = 0;
			pri = 0;
			break;
		case NL80211_CHAN_WIDTH_40:
			bw = 1;
			if (primary_freq > center_freq) {
				center = primary - 2;
				pri = 1; /* RTW_SC_20_UPPER */
			} else {
				center = primary + 2;
				pri = 2; /* RTW_SC_20_LOWER */
			}
			break;
		case NL80211_CHAN_WIDTH_80:
			bw = 2;
			if (primary_freq > center_freq) {
				if (primary_freq - center_freq == 10) {
					center = primary - 2;
					pri = 1;
				} else {
					center = primary - 6;
					pri = 3; /* RTW_SC_20_UPMOST */
				}
			} else {
				if (center_freq - primary_freq == 10) {
					center = primary + 2;
					pri = 2;
				} else {
					center = primary + 6;
					pri = 4; /* RTW_SC_20_LOWEST */
				}
			}
			break;
		default:
			return -EOPNOTSUPP;
		}
		if (rtw_rx_debug) {
			center = 6;
			bw = 0;
			pri = 0;
		}
		s->current_band = chan->band;
		s->current_center_ch = center;
		s->current_bw = bw;
		s->current_primary_idx = pri;
		s->has_channel = true;
		if (rtw_debug)
			dev_info(&s->pdev->dev, "dbg chan: ch=%u freq=%u band=%u width=%u cf1=%u -> center=%u bw=%u pri=%u run=%d\n",
				 primary, primary_freq, chan->band, chandef->width, center_freq, center, bw, pri, s->running);
		if (s->running)
			rtl8821ce_rs_set_channel(s->rdev, center, bw, pri);
	}

	if (changed & IEEE80211_CONF_CHANGE_PS) {
		bool enable = !!(hw->conf.flags & IEEE80211_CONF_PS) && !rtw_disable_lps;
		s->ps_enabled = enable;
		if (s->running) {
			if (enable) {
				s->last_activity = jiffies;
				mod_delayed_work(system_wq, &s->lps_work, msecs_to_jiffies(200));
			} else {
				cancel_delayed_work_sync(&s->lps_work);
				rtl8821ce_rs_set_lps(s->rdev, false, 2);
			}
		}
	}
	return 0;
}

static void rtl_apply_edca(struct rtl_pci_shim *s, u16 ac)
{
	const struct ieee80211_tx_queue_params *p;

	if (!s->running || ac >= IEEE80211_NUM_ACS || !s->edca_valid[ac])
		return;
	p = &s->edca_params[ac];
	rtl8821ce_rs_set_edca(s->rdev, (u8)ac, p->aifs, p->cw_min, p->cw_max,
			      p->txop, s->use_short_slot,
			      s->current_band == NL80211_BAND_5GHZ);
	if (rtw_debug)
		dev_info(&s->pdev->dev,
			 "edca_apply ac=%u slot=%u reg=%08x\n",
			 ac, s->use_short_slot ? 9 : 20,
			 readl(s->mmio + 0x0500 + ac * 4));
}

static void rtl_apply_all_edca(struct rtl_pci_shim *s)
{
	u16 ac;

	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++)
		rtl_apply_edca(s, ac);
}

static void rtl_ops_bss_info_changed(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				     struct ieee80211_bss_conf *conf, u64 changed)
{
	struct rtl_pci_shim *s = hw->priv;

	s->use_short_slot = conf->use_short_slot;
	if (changed & BSS_CHANGED_BSSID) {
		ether_addr_copy(s->bssid, conf->bssid);
		s->bssid_valid = true;
		if (s->running)
			rtl8821ce_rs_set_bssid(s->rdev, s->bssid);
	}
	if (changed & BSS_CHANGED_ASSOC) {
		s->associated = vif->cfg.assoc;
		s->aid = vif->cfg.aid;
		if (s->running) {
			rtl8821ce_rs_set_assoc(s->rdev, s->associated, s->aid);
			rtl_apply_all_edca(s);
		}
	}
	if (changed & BSS_CHANGED_ERP_SLOT)
		rtl_apply_all_edca(s);
}

static void rtl_ops_configure_filter(struct ieee80211_hw *hw, unsigned int changed_flags,
				     unsigned int *total_flags, u64 multicast)
{
	struct rtl_pci_shim *s = hw->priv;

	(void)changed_flags;
	(void)multicast;
	*total_flags &= FIF_ALLMULTI | FIF_FCSFAIL | FIF_OTHER_BSS |
			FIF_BCN_PRBRESP_PROMISC | FIF_CONTROL;
	s->filter_promisc = !!(*total_flags & FIF_OTHER_BSS);
	s->filter_allmulti = !!(*total_flags & FIF_ALLMULTI);
	s->filter_fcsfail = !!(*total_flags & FIF_FCSFAIL);
	s->filter_control = !!(*total_flags & FIF_CONTROL);
	s->filter_bcn_promisc = !!(*total_flags & FIF_BCN_PRBRESP_PROMISC);
	if (s->running)
		rtl8821ce_rs_set_rx_filter(s->rdev, s->filter_promisc, s->filter_allmulti,
					   s->filter_fcsfail, s->filter_control,
					   s->filter_bcn_promisc);
	if (rtw_rx_debug && s->running) {
		u32 rcr = readl(s->mmio + 0x0608) | 1;
		rcr &= ~0xc0;
		writel(rcr, s->mmio + 0x0608);
		writew(0xffff, s->mmio + 0x06a2);
	}
}

static int rtl_ops_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			   unsigned int link_id, u16 ac,
			   const struct ieee80211_tx_queue_params *params)
{
	struct rtl_pci_shim *s = hw->priv;

	(void)link_id;
	if (ac < IEEE80211_NUM_ACS) {
		s->edca_params[ac] = *params;
		s->edca_valid[ac] = true;
		s->use_short_slot = vif->bss_conf.use_short_slot;
		if (rtw_debug)
			dev_info(&s->pdev->dev,
				 "edca ac=%u aifs=%u cw=%u/%u txop=%u slot=%u\n",
				 ac, params->aifs, params->cw_min, params->cw_max,
				 params->txop, s->use_short_slot ? 9 : 20);
		rtl_apply_edca(s, ac);
	}
	return 0;
}

static int rtl_ops_sta_add(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			   struct ieee80211_sta *sta)
{
	struct rtl_pci_shim *s = hw->priv;
	bool band2g = s->current_band == NL80211_BAND_2GHZ;
	bool vht = sta->deflink.vht_cap.vht_supported;
	bool ht = sta->deflink.ht_cap.ht_supported;
	u32 ra_mask = 0, vht_bits = 0;
	u8 bw = 0, rate_id, top_rate, vht_en = 0;
	bool sgi = false, ldpc = false, stbc = false;
	u8 ampdu_factor, ampdu_density;
	u16 mcs_map = 0;
	unsigned long flags;
	int i;

	for (i = 0; i < IEEE80211_NUM_TIDS + 1; i++)
		rtl_txq_init_one(sta->txq[i]);
	spin_lock_irqsave(&s->txq_lock, flags);
	s->sta = sta;
	spin_unlock_irqrestore(&s->txq_lock, flags);

	if (vht) {
		mcs_map = le16_to_cpu(sta->deflink.vht_cap.vht_mcs.rx_mcs_map) & 0x3;
		if (mcs_map == IEEE80211_VHT_MCS_SUPPORT_0_9) {
			vht_bits = 0x3ff;
			top_rate = 0x35;
		} else if (mcs_map == IEEE80211_VHT_MCS_SUPPORT_0_8) {
			vht_bits = 0x1ff;
			top_rate = 0x34;
		} else if (mcs_map == IEEE80211_VHT_MCS_SUPPORT_0_7) {
			vht_bits = 0xff;
			top_rate = 0x33;
		} else {
			vht_bits = 0;
			top_rate = 0x2c;
		}
		ra_mask |= vht_bits << 12;
		vht_en = 1;
	} else if (ht) {
		ra_mask |= ((u32)sta->deflink.ht_cap.mcs.rx_mask[0]) << 12;
		top_rate = 0x13;
	} else {
		u32 sr = band2g ? sta->deflink.supp_rates[NL80211_BAND_2GHZ] :
				  (sta->deflink.supp_rates[NL80211_BAND_5GHZ] & 0xff);
		if (band2g && (sr & 0xff0))
			top_rate = 0x0b;
		else if (band2g)
			top_rate = 0x03;
		else
			top_rate = 0x0b;
	}

	if (band2g)
		ra_mask |= sta->deflink.supp_rates[NL80211_BAND_2GHZ] & 0xfff;
	else
		ra_mask |= (sta->deflink.supp_rates[NL80211_BAND_5GHZ] & 0xff) << 4;
	ra_mask &= 0x003fffff;

	if (sta->deflink.bandwidth >= IEEE80211_STA_RX_BW_80) {
		bw = 2;
		sgi = vht && (sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_SHORT_GI_80);
	} else if (sta->deflink.bandwidth == IEEE80211_STA_RX_BW_40) {
		bw = 1;
		sgi = ht && (sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SGI_40);
	} else {
		bw = 0;
		sgi = ht && (sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SGI_20);
	}
	if (vht)
		ldpc = !!(sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXLDPC);
	else if (ht)
		ldpc = !!(sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_LDPC_CODING);
	if (vht)
		stbc = !!(sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXSTBC_MASK);
	else if (ht)
		stbc = !!(sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_RX_STBC);

	if (vht)
		rate_id = band2g ? 11 : 10;
	else if (ht)
		rate_id = band2g ? (bw == 1 ? 1 : 3) : 5;
	else if (band2g)
		rate_id = (sta->deflink.supp_rates[NL80211_BAND_2GHZ] & 0xff0) ? 6 : 8;
	else
		rate_id = 7;

	ampdu_factor = (u8)((4U << (sta->deflink.ht_cap.ampdu_factor & 7)) - 1);
	if (ampdu_factor > 31)
		ampdu_factor = 31;
	ampdu_density = sta->deflink.ht_cap.ampdu_density & 7;

	s->sta_valid = true;
	s->sta_connected = true;
	s->sta_rate_id = rate_id;
	s->sta_top_rate = top_rate;
	s->sta_bw = bw;
	s->sta_sgi = sgi;
	s->sta_ldpc = ldpc;
	s->sta_stbc = stbc;
	s->sta_ampdu_density = ampdu_density;
	s->sta_ampdu_factor = ampdu_factor;
	s->sta_ra_mask = ra_mask;
	s->sta_vht_en = vht_en;

	if (s->running)
		rtl8821ce_rs_sta_notify(s->rdev, 0, true, rate_id, bw, sgi, ldpc,
					vht_en, ra_mask);
	return 0;
}

static int rtl_ops_sta_remove(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta)
{
	struct rtl_pci_shim *s = hw->priv;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&s->txq_lock, flags);
	s->sta = NULL;
	spin_unlock_irqrestore(&s->txq_lock, flags);
	for (i = 0; i < IEEE80211_NUM_TIDS + 1; i++)
		rtl_txq_cleanup_one(s, sta->txq[i]);
	s->sta_valid = false;
	s->sta_connected = false;
	if (s->running)
		rtl8821ce_rs_sta_notify(s->rdev, 0, false, 0, 0, false, false, 0, 0);
	return 0;
}

static int rtl_ops_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			   struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			   struct ieee80211_key_conf *key)
{
	struct rtl_pci_shim *s = hw->priv;
	static const u8 bcast[ETH_ALEN] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	const u8 *addr = sta ? sta->addr : bcast;
	u8 hw_key_type;

	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_WEP40:  hw_key_type = 1; break;
	case WLAN_CIPHER_SUITE_TKIP:   hw_key_type = 2; break;
	case WLAN_CIPHER_SUITE_CCMP:   hw_key_type = 4; break;
	case WLAN_CIPHER_SUITE_WEP104: hw_key_type = 5; break;
	default:
		return -EOPNOTSUPP;
	}

	if (cmd == SET_KEY) {
		int cam = rtl8821ce_rs_key_add(
			s->rdev, !!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE),
			key->keyidx, hw_key_type, addr, key->key, key->keylen);
		if (cam < 0)
			return cam;
		key->hw_key_idx = (u8)cam;
		if (hw_key_type == 2)
			key->flags |= IEEE80211_KEY_FLAG_GENERATE_MMIC;
		if (hw_key_type == 4)
			key->flags |= IEEE80211_KEY_FLAG_SW_MGMT_TX;
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV;
	} else {
		rtl_wait_tx_idle(s, 100);
		rtl8821ce_rs_key_del(s->rdev, key->hw_key_idx);
	}
	return 0;
}

static int rtl_ops_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				struct ieee80211_ampdu_params *params)
{
	switch (params->action) {
	case IEEE80211_AMPDU_TX_START:
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;
	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		rtl_txq_set_ampdu(params->sta, params->tid, false);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, params->sta->addr, params->tid);
		return 0;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		rtl_txq_set_ampdu(params->sta, params->tid, true);
		return 0;
	case IEEE80211_AMPDU_RX_START:
	case IEEE80211_AMPDU_RX_STOP:
		return 0;
	default:
		return -ENOTSUPP;
	}
}

static int rtl_ops_set_antenna(struct ieee80211_hw *hw, int radio_idx,
			       u32 tx_ant, u32 rx_ant)
{
	struct rtl_pci_shim *s = hw->priv;
	u8 mode;

	(void)radio_idx;
	(void)tx_ant;
	if (rx_ant == 1)
		mode = 4; /* FixMain */
	else if (rx_ant == 2)
		mode = 5; /* FixAux */
	else
		mode = 2; /* AutoByEfuse / SW diversity */
	rtl8821ce_rs_set_antdiv(s->rdev, mode);
	return 0;
}

static int rtl_ops_get_antenna(struct ieee80211_hw *hw, int radio_idx,
			       u32 *tx_ant, u32 *rx_ant)
{
	struct rtl_pci_shim *s = hw->priv;
	u8 active = rtl8821ce_rs_get_active_antenna(s->rdev);

	(void)radio_idx;
	*tx_ant = active ? 2 : 1;
	*rx_ant = active ? 2 : 1;
	return 0;
}

static int rtl_ops_set_rts_threshold(struct ieee80211_hw *hw, int radio_idx, u32 value)
{
	struct rtl_pci_shim *s = hw->priv;
	(void)radio_idx;
	s->rts_threshold = value;
	return 0;
}

static void rtl_ops_sw_scan_start(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				  const u8 *mac_addr)
{
	struct rtl_pci_shim *s = hw->priv;
	s->dbg_scan_start++;
	s->scanning = true;
	cancel_delayed_work(&s->lps_work);
	if (s->running) {
		rtl8821ce_rs_set_scanning(s->rdev, true);
		rtl8821ce_rs_set_lps(s->rdev, false, 2);
	}
}

static void rtl_ops_sw_scan_complete(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct rtl_pci_shim *s = hw->priv;
	s->dbg_scan_done++;
	s->scanning = false;
	if (s->running)
		rtl8821ce_rs_set_scanning(s->rdev, false);
	if (s->running && s->ps_enabled && !rtw_disable_lps)
		mod_delayed_work(system_wq, &s->lps_work, msecs_to_jiffies(100));
}

static void rtl_ops_mgd_prepare_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				   struct ieee80211_prep_tx_info *info)
{
	struct rtl_pci_shim *s = hw->priv;
	if (s->running)
		rtl8821ce_rs_prepare_tx(s->rdev, s->associated);
}

static bool rtl_ops_can_aggregate_in_amsdu(struct ieee80211_hw *hw,
					   struct sk_buff *head, struct sk_buff *skb)
{
	struct rtl_pci_shim *s = hw->priv;
	return s->current_band != NL80211_BAND_2GHZ;
}

static void rtl_ops_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  u32 queues, bool drop)
{
	struct rtl_pci_shim *s = hw->priv;
	(void)vif;
	(void)queues;
	(void)drop;
	rtl_wait_tx_idle(s, 200);
}

static const struct ieee80211_ops rtl_shim_mac_ops = {
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
	.tx = rtl_ops_tx,
	.wake_tx_queue = rtl_ops_wake_tx_queue,
	.start = rtl_ops_start,
	.stop = rtl_ops_stop,
	.add_interface = rtl_ops_add_interface,
	.remove_interface = rtl_ops_remove_interface,
	.config = rtl_ops_config,
	.bss_info_changed = rtl_ops_bss_info_changed,
	.configure_filter = rtl_ops_configure_filter,
	.conf_tx = rtl_ops_conf_tx,
	.sta_add = rtl_ops_sta_add,
	.sta_remove = rtl_ops_sta_remove,
	.set_key = rtl_ops_set_key,
	.ampdu_action = rtl_ops_ampdu_action,
	.set_antenna = rtl_ops_set_antenna,
	.get_antenna = rtl_ops_get_antenna,
	.set_rts_threshold = rtl_ops_set_rts_threshold,
	.sw_scan_start = rtl_ops_sw_scan_start,
	.sw_scan_complete = rtl_ops_sw_scan_complete,
	.mgd_prepare_tx = rtl_ops_mgd_prepare_tx,
	.can_aggregate_in_amsdu = rtl_ops_can_aggregate_in_amsdu,
	.flush = rtl_ops_flush,
};

static void rtl_init_bands(struct rtl_pci_shim *s)
{
	struct ieee80211_sta_ht_cap *ht2 = &s->band_2g.ht_cap;
	struct ieee80211_sta_ht_cap *ht5 = &s->band_5g.ht_cap;
	struct ieee80211_sta_vht_cap *vht5 = &s->band_5g.vht_cap;

	s->band_2g.band = NL80211_BAND_2GHZ;
	s->band_2g.channels = rtl_channels_2g;
	s->band_2g.n_channels = ARRAY_SIZE(rtl_channels_2g);
	s->band_2g.bitrates = rtl_rates;
	s->band_2g.n_bitrates = ARRAY_SIZE(rtl_rates);

	ht2->ht_supported = true;
	ht2->cap = IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40 |
		   IEEE80211_HT_CAP_SUP_WIDTH_20_40 | IEEE80211_HT_CAP_DSSSCCK40 |
		   IEEE80211_HT_CAP_MAX_AMSDU |
		   (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	ht2->ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	ht2->ampdu_density = IEEE80211_HT_MPDU_DENSITY_2;
	ht2->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	ht2->mcs.rx_mask[0] = 0xff;
	ht2->mcs.rx_mask[4] = 0x01;
	ht2->mcs.rx_highest = cpu_to_le16(150);

	s->band_5g.band = NL80211_BAND_5GHZ;
	s->band_5g.channels = rtl_channels_5g;
	s->band_5g.n_channels = ARRAY_SIZE(rtl_channels_5g);
	s->band_5g.bitrates = rtl_rates + 4;
	s->band_5g.n_bitrates = ARRAY_SIZE(rtl_rates) - 4;
	*ht5 = *ht2;

	vht5->vht_supported = true;
	vht5->cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 |
		    IEEE80211_VHT_CAP_SHORT_GI_80 |
		    IEEE80211_VHT_CAP_RXSTBC_1 |
		    IEEE80211_VHT_CAP_HTC_VHT |
		    IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
		    IEEE80211_VHT_CAP_MU_BEAMFORMEE_CAPABLE |
		    (3 << IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT) |
		    IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK;
	vht5->vht_mcs.rx_mcs_map = cpu_to_le16(0xfffe);
	vht5->vht_mcs.tx_mcs_map = cpu_to_le16(0xfffe);
	vht5->vht_mcs.rx_highest = cpu_to_le16(390);
	vht5->vht_mcs.tx_highest = cpu_to_le16(390);

	s->hw->wiphy->bands[NL80211_BAND_2GHZ] = &s->band_2g;
	s->hw->wiphy->bands[NL80211_BAND_5GHZ] = &s->band_5g;
}

/* ---- PCI Probe / Remove / PM -------------------------------------------- */
/* rtw_mdio_write(): PCIe PHY parameter write via REG_MDIO_V1/REG_PCIE_MIX_CFG. */
static void rtl_mdio_write(struct rtl_pci_shim *s, u8 addr, u16 data, bool g1)
{
	u8 page, wflag;
	int cnt;

	writew(data, s->mmio + 0x03f4);
	page = addr < 32 ? 0 : 1;
	page += g1 ? 0 : 2;
	writeb(addr & 0x1f, s->mmio + 0x03f8);
	writeb(page, s->mmio + 0x03fb);
	writel(readl(s->mmio + 0x03f8) | (1u << 5), s->mmio + 0x03f8);
	for (cnt = 0; cnt < 20; cnt++) {
		wflag = (readl(s->mmio + 0x03f8) >> 5) & 1;
		if (!wflag)
			return;
		udelay(10);
	}
	dev_warn(&s->pdev->dev, "MDIO write 0x%02x failed\n", addr);
}

static int rtl_shim_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct ieee80211_hw *hw;
	struct rtl_pci_shim *shim;
	struct rtl_host_ops ops;
	unsigned int irq_flags;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);
	pcie_capability_set_word(pdev, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_COMP_TMOUT_DIS);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = pcim_iomap_regions(pdev, BIT(2), KBUILD_MODNAME);
	if (ret)
		return ret;

	hw = ieee80211_alloc_hw(sizeof(*shim), &rtl_shim_mac_ops);
	if (!hw)
		return -ENOMEM;

	shim = hw->priv;
	shim->hw = hw;
	shim->pdev = pdev;
	shim->mmio = pcim_iomap_table(pdev)[2];
	shim->current_band = NL80211_BAND_2GHZ;
	shim->current_center_ch = 1;
	shim->current_bw = 0;
	shim->rts_threshold = (u32)-1;
	spin_lock_init(&shim->irq_lock);
	spin_lock_init(&shim->hwirq_lock);
	INIT_DELAYED_WORK(&shim->watchdog_work, rtl_watchdog_cb);
	INIT_DELAYED_WORK(&shim->lps_work, rtl_lps_work);
	spin_lock_init(&shim->txq_lock);
	INIT_LIST_HEAD(&shim->txqs);
	tasklet_setup(&shim->tx_tasklet, rtl_tx_tasklet_fn);
	INIT_WORK(&shim->ba_work, rtl_txq_ba_work);
	pci_set_drvdata(pdev, shim);

	ops = (struct rtl_host_ops) {
		.ctx = shim,
		.read8 = shim_read8,
		.read16 = shim_read16,
		.read32 = shim_read32,
		.write8 = shim_write8,
		.write16 = shim_write16,
		.write32 = shim_write32,
		.pci_cfg_read8 = shim_cfg_read8,
		.pci_cfg_write8 = shim_cfg_write8,
		.send_rsvd_pkt = shim_send_rsvd_pkt,
		.send_h2c_pkt = shim_send_h2c_pkt,
		.udelay = shim_udelay,
		.msleep = shim_msleep,
		.log_msg = shim_log,
		.hci_setup = shim_hci_setup,
	};

	shim->rdev = rtl8821ce_rs_create(&ops);
	if (!shim->rdev) {
		ret = -ENOMEM;
		goto err_hw;
	}

	ret = rtl_alloc_rings(shim);
	if (ret)
		goto err_rust;

	ret = rtl8821ce_rs_probe(shim->rdev, shim->mac_addr);
	rtl_release_rsvd_page(shim);
	if (ret)
		goto err_rings;

	if (!is_valid_ether_addr(shim->mac_addr)) {
		eth_random_addr(shim->mac_addr);
		dev_warn(&pdev->dev, "invalid efuse MAC, using random address\n");
	}

	rtl8821ce_rs_set_antdiv(shim->rdev, (u8)clamp(rtw_antdiv_mode, 0, 5));
	rtl8821ce_rs_set_txpwr_boost(shim->rdev, (s8)clamp(rtw_txpwr_boost, -8, 8));

	SET_IEEE80211_DEV(hw, &pdev->dev);
	SET_IEEE80211_PERM_ADDR(hw, shim->mac_addr);
	hw->extra_tx_headroom = TX_DESC_SZ;
	hw->queues = 4;
	hw->txq_data_size = sizeof(struct rtl_txq);
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	hw->wiphy->max_scan_ssids = 4;
	hw->wiphy->max_scan_ie_len = IEEE80211_MAX_DATA_LEN;
	hw->wiphy->available_antennas_tx = 3;
	hw->wiphy->available_antennas_rx = 3;

	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, RX_INCLUDES_FCS);
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, SUPPORTS_PS);
	ieee80211_hw_set(hw, SUPPORTS_DYNAMIC_PS);
	ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
	ieee80211_hw_set(hw, SUPPORTS_AMSDU_IN_AMPDU);
	ieee80211_hw_set(hw, HAS_RATE_CONTROL);
	ieee80211_hw_set(hw, SINGLE_SCAN_ON_ALL_BANDS);
	rtl_init_bands(shim);
	shim->rts_threshold = hw->wiphy->rts_threshold;

	shim->dummy_dev = alloc_netdev_dummy(0);
	if (!shim->dummy_dev) {
		ret = -ENOMEM;
		goto err_rings;
	}
	netif_napi_add(shim->dummy_dev, &shim->napi, rtl_napi_poll);

	irq_flags = PCI_IRQ_INTX;
	if (!rtw_disable_msi)
		irq_flags |= PCI_IRQ_MSI;
	ret = pci_alloc_irq_vectors(pdev, 1, 1, irq_flags);
	if (ret < 0)
		goto err_netdev;

	ret = request_threaded_irq(pci_irq_vector(pdev, 0), rtl_shim_irq_hard,
				   rtl_shim_irq_thread, IRQF_SHARED,
				   KBUILD_MODNAME, shim);
	if (ret)
		goto err_irq_vec;

	/* rtw_pci_phy_cfg(): PCIe PHY gen1 tuning (MDIO 0x09 = 0x6380). */
	rtl_mdio_write(shim, 0x09, 0x6380, true);

	ret = ieee80211_register_hw(hw);
	if (ret)
		goto err_req_irq;

	return 0;

err_req_irq:
	free_irq(pci_irq_vector(pdev, 0), shim);
err_irq_vec:
	pci_free_irq_vectors(pdev);
err_netdev:
	netif_napi_del(&shim->napi);
	free_netdev(shim->dummy_dev);
err_rings:
	rtl_free_rings(shim);
err_rust:
	rtl8821ce_rs_destroy(shim->rdev);
err_hw:
	ieee80211_free_hw(hw);
	return ret;
}

static void rtl_shim_remove(struct pci_dev *pdev)
{
	struct rtl_pci_shim *shim = pci_get_drvdata(pdev);

	if (!shim)
		return;
	ieee80211_unregister_hw(shim->hw);
	tasklet_kill(&shim->tx_tasklet);
	cancel_work_sync(&shim->ba_work);
	cancel_delayed_work_sync(&shim->watchdog_work);
	cancel_delayed_work_sync(&shim->lps_work);
	free_irq(pci_irq_vector(pdev, 0), shim);
	pci_free_irq_vectors(pdev);
	netif_napi_del(&shim->napi);
	free_netdev(shim->dummy_dev);
	/* Quiesce DMA before rings are freed: if unregister skipped .stop
	 * (interface was down), make sure the MAC is off anyway. */
	if (shim->running)
		rtl_ops_stop(shim->hw, false);
	rtl8821ce_rs_stop(shim->rdev);
	pci_clear_master(pdev);
	rtl_release_rsvd_page(shim);
	rtl_free_rings(shim);
	rtl8821ce_rs_destroy(shim->rdev);
	ieee80211_free_hw(shim->hw);
}

static int __maybe_unused rtl_shim_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct rtl_pci_shim *shim = pci_get_drvdata(pdev);
	int ret;

	shim->pm_owned = shim->running;
	if (shim->pm_owned) {
		cancel_delayed_work_sync(&shim->watchdog_work);
		cancel_delayed_work_sync(&shim->lps_work);
		rtl_disable_interrupts(shim);
		synchronize_irq(pci_irq_vector(pdev, 0));
		if (shim->napi_started) {
			napi_synchronize(&shim->napi);
			napi_disable(&shim->napi);
			shim->napi_started = false;
		}
		rtl_purge_tx_rings(shim);
		rtl_release_rsvd_page(shim);
		ret = rtl8821ce_rs_suspend(shim->rdev);
		if (ret)
			dev_warn(dev, "Rust suspend failed: %d\n", ret);
		shim->running = false;
		tasklet_kill(&shim->tx_tasklet);
	}
	pci_save_state(pdev);
	pci_disable_device(pdev);
	ret = pci_set_power_state(pdev, PCI_D3hot);
	if (ret)
		dev_warn(dev, "pci_set_power_state(D3hot) failed: %d\n", ret);
	return 0;
}

static int __maybe_unused rtl_shim_resume(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct rtl_pci_shim *shim = pci_get_drvdata(pdev);
	int ret;

	ret = pci_set_power_state(pdev, PCI_D0);
	if (ret)
		return ret;
	ret = pci_enable_device(pdev);
	if (ret)
		return ret;
	pci_restore_state(pdev);
	pci_set_master(pdev);
	pcie_capability_set_word(pdev, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_COMP_TMOUT_DIS);
	msleep(10);

	/* Always restore ring/DMA registers before any firmware download: D3hot
	 * may have lost the MMIO contents. mac80211 will call .start() later to
	 * bring the device up if it stopped it on suspend. */
	if (!shim->pm_owned) {
		rtl_program_ring_regs(shim);
		return 0;
	}

	rtl_program_ring_regs(shim);
	ret = rtl8821ce_rs_resume(shim->rdev);
	if (ret)
		return ret;
	rtl_release_rsvd_page(shim);
	rtl_program_ring_regs(shim);

	shim->running = true;
	napi_enable(&shim->napi);
	shim->napi_started = true;
	rtl_enable_interrupts(shim, false);
	rtl8821ce_rs_send_fw_info(shim->rdev);
	schedule_delayed_work(&shim->watchdog_work, msecs_to_jiffies(2000));
	if (shim->ps_enabled && !rtw_disable_lps)
		mod_delayed_work(system_wq, &shim->lps_work, msecs_to_jiffies(100));
	shim->pm_owned = false;
	return 0;
}

static SIMPLE_DEV_PM_OPS(rtl_shim_pm_ops, rtl_shim_suspend, rtl_shim_resume);

static const struct pci_device_id rtl_shim_id_table[] = {
	{ PCI_DEVICE(RTL8821CE_VENDOR_ID, RTL8821CE_DEVICE_ID_B821) },
	{ PCI_DEVICE(RTL8821CE_VENDOR_ID, RTL8821CE_DEVICE_ID_C821) },
	{}
};
MODULE_DEVICE_TABLE(pci, rtl_shim_id_table);

static struct pci_driver rtl_shim_pci_driver = {
	.name = "rtl8821ce_rs",
	.id_table = rtl_shim_id_table,
	.probe = rtl_shim_probe,
	.remove = rtl_shim_remove,
	.driver.pm = &rtl_shim_pm_ops,
};
module_pci_driver(rtl_shim_pci_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("rtl8821ce-rs");
MODULE_DESCRIPTION("Standalone Rust+C-shim driver for Realtek RTL8821CE (Windows-parity v0.2)");
