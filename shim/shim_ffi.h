#ifndef _RTL8821CE_RS_SHIM_FFI_H_
#define _RTL8821CE_RS_SHIM_FFI_H_

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#include <stdbool.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#endif

/*
 * Opaque host handle passed from the Linux PCI/mac80211 C shim into Rust.
 * All MMIO, DMA, IRQ, and sleep/delay operations go through this vtable so
 * the Rust core remains OS-independent and unit-testable.
 */
struct rtl_host_ops {
	void *ctx;
	u8 (*read8)(void *ctx, u32 addr);
	u16 (*read16)(void *ctx, u32 addr);
	u32 (*read32)(void *ctx, u32 addr);
	void (*write8)(void *ctx, u32 addr, u8 val);
	void (*write16)(void *ctx, u32 addr, u16 val);
	void (*write32)(void *ctx, u32 addr, u32 val);

	u8 (*pci_cfg_read8)(void *ctx, u32 offset);
	void (*pci_cfg_write8)(void *ctx, u32 offset, u8 val);

	int (*send_rsvd_pkt)(void *ctx, u16 pg_addr, const u8 *buf, u32 len);
	int (*send_h2c_pkt)(void *ctx, const u8 *buf, u32 len);
	void (*udelay)(void *ctx, u32 us);
	void (*msleep)(void *ctx, u32 ms);
	void (*log_msg)(void *ctx, u8 level, const char *msg, u32 len);
	int (*hci_setup)(void *ctx);
};

/* Log levels */
#define RTL_LOG_ERR  0
#define RTL_LOG_WARN 1
#define RTL_LOG_INFO 2
#define RTL_LOG_DBG  3

/* Driver state handle allocated/owned by Rust */
struct rtl_dev;

/* Lifecycle */
struct rtl_dev *rtl8821ce_rs_create(const struct rtl_host_ops *ops);
void rtl8821ce_rs_destroy(struct rtl_dev *dev);

/* Hardware init / power / firmware */
int rtl8821ce_rs_probe(struct rtl_dev *dev, u8 *mac_out);
int rtl8821ce_rs_start(struct rtl_dev *dev);
void rtl8821ce_rs_stop(struct rtl_dev *dev);
int rtl8821ce_rs_suspend(struct rtl_dev *dev);
int rtl8821ce_rs_resume(struct rtl_dev *dev);
void rtl8821ce_rs_send_fw_info(struct rtl_dev *dev);
void rtl8821ce_rs_prepare_tx(struct rtl_dev *dev, bool associated);
void rtl8821ce_rs_on_traffic(struct rtl_dev *dev);

/* Radio / Channel / MAC state / Data path */
void rtl8821ce_rs_set_channel(struct rtl_dev *dev, u8 channel, u8 bw, u8 primary_ch_idx);
void rtl8821ce_rs_set_mac_addr(struct rtl_dev *dev, const u8 *mac);
void rtl8821ce_rs_set_bssid(struct rtl_dev *dev, const u8 *bssid);
void rtl8821ce_rs_set_assoc(struct rtl_dev *dev, bool associated, u16 aid);
void rtl8821ce_rs_sta_notify(struct rtl_dev *dev, u8 mac_id, bool connected,
			     u8 rate_id, u8 bw, bool sgi, bool ldpc,
			     u8 vht_en, u32 ra_mask);
int rtl8821ce_rs_key_add(struct rtl_dev *dev, bool pairwise, u8 key_idx,
			 u8 hw_key_type, const u8 *mac_addr,
			 const u8 *key_bytes, u8 key_len);
void rtl8821ce_rs_key_del(struct rtl_dev *dev, u8 cam_idx);
void rtl8821ce_rs_set_rx_filter(struct rtl_dev *dev, bool promisc, bool allmulti,
				bool fcsfail, bool control, bool bcn_promisc);
void rtl8821ce_rs_encode_tx_desc(struct rtl_dev *dev, u8 *desc_out, u16 pkt_size,
				 u8 mac_id, u8 qsel, u8 rate_id, u8 sec_type,
				 u8 rate_idx, u8 bw, bool short_gi,
				 bool ldpc, bool stbc, bool agg_en,
				 bool use_rate, bool use_rts, bool bmc,
				 u8 ampdu_density, u8 ampdu_factor,
				 bool hw_seq, u16 sw_seq);
int rtl8821ce_rs_decode_rx_desc(struct rtl_dev *dev, const u8 *desc_in,
				u16 *pkt_len_out, u16 *payload_off_out,
				bool *is_c2h_out, bool *crc_err_out,
				int8_t *signal_dbm_out, u8 *rx_rate_out,
				u8 *bw_out, bool *decrypted_out);
int8_t rtl8821ce_rs_filter_rssi(struct rtl_dev *dev, int8_t raw_dbm, bool from_bss);

/* Interrupts, C2H & watchdog */
void rtl8821ce_rs_handle_irq(struct rtl_dev *dev, u32 hisr, u32 hisre);
void rtl8821ce_rs_handle_c2h(struct rtl_dev *dev, const u8 *pkt, u32 len);
void rtl8821ce_rs_watchdog(struct rtl_dev *dev, bool associated, u8 rssi_pct);
void rtl8821ce_rs_set_phy_stats(struct rtl_dev *dev, u16 tx_tp, u16 rx_tp,
				u8 tx_rate, u8 rx_rate, u8 rx_evm);
u32 rtl8821ce_rs_get_crc_stats(struct rtl_dev *dev);

/* Config / tuning */
void rtl8821ce_rs_set_lps(struct rtl_dev *dev, bool enable, u8 smart_ps);
void rtl8821ce_rs_set_scanning(struct rtl_dev *dev, bool scanning);
void rtl8821ce_rs_set_edca(struct rtl_dev *dev, u8 ac, u8 aifsn, u16 cw_min,
			   u16 cw_max, u16 txop, bool short_slot, bool is_5g);
void rtl8821ce_rs_set_antdiv(struct rtl_dev *dev, u8 mode);
void rtl8821ce_rs_set_txpwr_boost(struct rtl_dev *dev, int8_t boost);
u8 rtl8821ce_rs_get_active_antenna(struct rtl_dev *dev);

#endif /* _RTL8821CE_RS_SHIM_FFI_H_ */
