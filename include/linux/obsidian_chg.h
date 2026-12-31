/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Obsidian Fast-Charge & True-Charge Engine (sm6250 / miatoll)
 *
 * Exposes /sys/kernel/obsidian_chg/ for runtime fast-charge unlock across
 * all chargers (original 22W/33W Xiaomi, 3rd-party USB-PD/PPS, QC2/3/3.5,
 * DCP, FLOAT, and non-compliant cables), Two-Stage True-Charge anti-phantom
 * saturation, and mandatory critical hardware/thermal safety guards.
 */

#ifndef _LINUX_OBSIDIAN_CHG_H
#define _LINUX_OBSIDIAN_CHG_H

#include <linux/types.h>

struct smb_charger;

/* Fast-charge operating modes */
#define OBSIDIAN_CHG_MODE_STOCK		0	/* Stock Xiaomi/QTI behavior */
#define OBSIDIAN_CHG_MODE_FAST		1	/* Fast Charge: unlock thermal/PD/QC/DCP/FLOAT */
#define OBSIDIAN_CHG_MODE_TURBO		2	/* Max Turbo: full hardware capability + critical safety only */

/* Hard-safety thermal bounds (degC) - strictly clamped in kernel */
#define OBSIDIAN_CHG_CRIT_TEMP_MIN_C	44
#define OBSIDIAN_CHG_CRIT_TEMP_MAX_C	50
#define OBSIDIAN_CHG_CRIT_TEMP_DEF_C	47	/* 45C soft step-down, 47C emergency hard cutoff */
#define OBSIDIAN_CHG_SOFT_OFFSET_C	2	/* soft = crit_temp_c - 2C (45C @ default 47C) */
#define OBSIDIAN_CHG_SOFT_HYST_DC	20	/* 2.0C hysteresis to exit soft thermal throttle */
#define OBSIDIAN_CHG_HYST_C		3	/* resume after cooling 3C below crit (44C @ 47C) */

/* Terminal-voltage overshoot protection bounds (mV) */
#define OBSIDIAN_CHG_OV_BULK_EXIT_MV	4485	/* Exit Stage 1 FFC -> Stage 2 4.45V CV */
#define OBSIDIAN_CHG_OV_CV_CLAMP_MV	4470	/* Step down FCC in Stage 2 if VBAT overshoots */
#define OBSIDIAN_CHG_OV_HARD_CLAMP_MV	4490	/* Hard step-down in any stage */
#define OBSIDIAN_CHG_OV_PROACTIVE_MV	4458	/* Proactive CV step-down on aged/high-ESR cells */
#define OBSIDIAN_CHG_OV_CLEAR_MV	4445	/* Clear OV clamp hysteresis */
#define OBSIDIAN_CHG_OV_STEP_DWELL_MS	20000	/* Min dwell per monotonic taper step */
#define OBSIDIAN_CHG_OV_MIN_FCC_UA	500000	/* Lowest adaptive OV/IR taper floor (500mA) */

/* Aged / high-ESR cell automatic real-time adaptation bounds */
#define OBSIDIAN_CHG_HIGH_ESR_MOHM	120	/* >= 120 mOhm: enable aged/high-IR protection */
#define OBSIDIAN_CHG_SEVERE_ESR_MOHM	160	/* >= 160 mOhm: stricter IR-aware bulk cap */
#define OBSIDIAN_CHG_CP_OFF_ESR_MOHM	140	/* >= 140 mOhm: keep charge pump disabled */
#define OBSIDIAN_CHG_LOW_SOH_PCT	85	/* <= 85% SOH: treat cell as aged */
#define OBSIDIAN_CHG_AGED_BULK_FCC_UA	2200000	/* 2.2A safe bulk cap when aged/high-ESR */
#define OBSIDIAN_CHG_SEVERE_BULK_FCC_UA	1800000	/* 1.8A safe bulk cap when ESR >= 160 mOhm */
#define OBSIDIAN_CHG_AGED_FFC_MAX_SOC	75	/* Earlier CV/CP/FFC cutoff SOC on aged cells */
#define OBSIDIAN_CHG_AGED_FFC_MAX_MV	4380	/* Earlier Stage 2 True-CV entry on aged cells */

/* USB-PD / VBUS spike & OVLO-mitigation bounds */
#define OBSIDIAN_CHG_SAFE_PD_MAX_UV	5000000	/* Force 5V PD when aged_cell or OV clamp active */
#define OBSIDIAN_CHG_ABS_PD_MAX_UV	10500000/* Universal ceiling protecting PM6150/SMB1398 */
#define OBSIDIAN_CHG_SAFE_PD_MAX_MA	2000	/* 5V/2A (10W) safe PD cap on aged cells */
#define OBSIDIAN_CHG_VBUS_SOFT_OV_MV	5800	/* Warn/cap ICL if >5.8V while 5V guard active */
#define OBSIDIAN_CHG_VBUS_HARD_OV_MV	10200	/* Universal adapter surge throttle (500mA) */
#define OBSIDIAN_CHG_VBUS_SUSP_MV	11200	/* Isolate USBIN before PM6150 OVLO */
#define OBSIDIAN_CHG_VBUS_CLEAR_MV	9500	/* Hysteresis release for VBUS surge latch */
#define OBSIDIAN_CHG_VBUS_HOLD_MS	10000	/* Hold VBUS surge clamp at least 10s */

/* Cold lithium-plating protection bounds (decidegrees C) */
#define OBSIDIAN_CHG_COLD_STOP_DC	0	/* <= 0.0C: emergency stop */
#define OBSIDIAN_CHG_COLD_RESUME_DC	30	/* >= 3.0C: resume from cold stop */
#define OBSIDIAN_CHG_COLD_SLOW_DC	50	/* <= 5.0C: cap FCC to 1000mA */
#define OBSIDIAN_CHG_COLD_MIN_DC	20	/* <= 2.0C: cap FCC to 500mA */

/* Two-Stage True-Charge saturation thresholds */
#define OBSIDIAN_CHG_TRUE_ITERM_MA	(-220)	/* Hardware SMB5 termination (replaces -541mA FFC) */
#define OBSIDIAN_CHG_TRUE_QG_ITERM_UA	250000	/* Fuel gauge full current (replaces 933mA FFC) */
#define OBSIDIAN_CHG_TRUE_CV_FV_UV	4450000	/* Safe rated LiHV saturation float voltage */
#define OBSIDIAN_CHG_TRUE_CV_ENTER_SOC	90	/* Enter Stage 2 True-CV at >= 90% raw SOC */
#define OBSIDIAN_CHG_TRUE_CV_EXIT_SOC	86	/* Hysteresis exit back to Stage 1 */
#define OBSIDIAN_CHG_TRUE_CV_ENTER_MV	4445	/* Or when VBAT >= 4445mV */
#define OBSIDIAN_CHG_TRUE_CV_EXIT_MV	4360

/* Guard states exposed in /sys/kernel/obsidian_chg/status */
enum obsidian_chg_guard_state {
	OBSIDIAN_GUARD_OK = 0,
	OBSIDIAN_GUARD_SOFT_THERM = 1,
	OBSIDIAN_GUARD_CRIT_STOP = 2,
	OBSIDIAN_GUARD_COLD_STOP = 3,
	OBSIDIAN_GUARD_BYPASS = 4,
	OBSIDIAN_GUARD_OV_CLAMP = 5,
};

/* Two-stage charging state */
enum obsidian_chg_stage {
	OBSIDIAN_STAGE_IDLE = 0,
	OBSIDIAN_STAGE_BULK = 1,
	OBSIDIAN_STAGE_TRUE_CV = 2,
};

#ifdef CONFIG_QPNP_SMB5

/* Registration & lifecycle hooks (called from qpnp-smb5 / smb5-lib) */
void obsidian_chg_register_smb5(struct smb_charger *chg);
void obsidian_chg_unregister_smb5(struct smb_charger *chg);
void obsidian_chg_notify_usb_present(bool present);
void obsidian_chg_request_reeval(void);

/* Fuel-gauge telemetry feed (called locklessly from qpnp-qg) */
void obsidian_chg_update_qg_soc(int raw_soc, int msoc, int cc_soc);

/* Lockless state queries safe from any charger/PD/QG context */
int obsidian_chg_get_mode(void);
bool obsidian_chg_is_fast_active(void);
bool obsidian_chg_is_turbo_active(void);
bool obsidian_chg_is_true_charge_enabled(void);
bool obsidian_chg_is_true_cv_stage(void);
bool obsidian_chg_is_cell_aged(void);
bool obsidian_chg_is_ov_clamp_active(void);
bool obsidian_chg_should_force_5v_pd(void);
bool obsidian_chg_is_vbus_ov_active(void);
bool obsidian_chg_is_usb_fast_charge(void);
bool obsidian_chg_unlock_pd_limits(void);
int obsidian_chg_get_soft_temp_dc(void);
int obsidian_chg_get_crit_temp_dc(void);
int obsidian_chg_get_guard_state(void);
int obsidian_chg_get_rbat_mohm(void);
int obsidian_chg_get_soh_pct(void);
int obsidian_chg_get_ffc_cutoff_soc(void);
int obsidian_chg_get_cp_cutoff_soc(int dt_cutoff_soc);
int obsidian_chg_get_true_iterm_ma(void);
int obsidian_chg_get_true_qg_iterm_ua(void);
int obsidian_chg_get_sdp_current_ua(int default_ua);
int obsidian_chg_get_float_current_ua(int default_ua);
int obsidian_chg_get_dcp_current_ua(int default_ua);
int obsidian_chg_get_hvdcp2_current_ua(int default_ua);

#else /* !CONFIG_QPNP_SMB5 */

static inline void obsidian_chg_register_smb5(struct smb_charger *chg) {}
static inline void obsidian_chg_unregister_smb5(struct smb_charger *chg) {}
static inline void obsidian_chg_notify_usb_present(bool present) {}
static inline void obsidian_chg_request_reeval(void) {}
static inline void obsidian_chg_update_qg_soc(int raw_soc, int msoc, int cc_soc) {}
static inline int obsidian_chg_get_mode(void) { return 0; }
static inline bool obsidian_chg_is_fast_active(void) { return false; }
static inline bool obsidian_chg_is_turbo_active(void) { return false; }
static inline bool obsidian_chg_is_true_charge_enabled(void) { return false; }
static inline bool obsidian_chg_is_true_cv_stage(void) { return false; }
static inline bool obsidian_chg_is_cell_aged(void) { return false; }
static inline bool obsidian_chg_is_ov_clamp_active(void) { return false; }
static inline bool obsidian_chg_should_force_5v_pd(void) { return false; }
static inline bool obsidian_chg_is_vbus_ov_active(void) { return false; }
static inline bool obsidian_chg_is_usb_fast_charge(void) { return false; }
static inline bool obsidian_chg_unlock_pd_limits(void) { return false; }
static inline int obsidian_chg_get_soft_temp_dc(void) { return 450; }
static inline int obsidian_chg_get_crit_temp_dc(void) { return 490; }
static inline int obsidian_chg_get_guard_state(void) { return 0; }
static inline int obsidian_chg_get_rbat_mohm(void) { return -1; }
static inline int obsidian_chg_get_soh_pct(void) { return -1; }
static inline int obsidian_chg_get_ffc_cutoff_soc(void) { return 90; }
static inline int obsidian_chg_get_cp_cutoff_soc(int dt_cutoff_soc) { return dt_cutoff_soc; }
static inline int obsidian_chg_get_true_iterm_ma(void) { return -220; }
static inline int obsidian_chg_get_true_qg_iterm_ua(void) { return 250000; }
static inline int obsidian_chg_get_sdp_current_ua(int default_ua) { return default_ua; }
static inline int obsidian_chg_get_float_current_ua(int default_ua) { return default_ua; }
static inline int obsidian_chg_get_dcp_current_ua(int default_ua) { return default_ua; }
static inline int obsidian_chg_get_hvdcp2_current_ua(int default_ua) { return default_ua; }

#endif /* CONFIG_QPNP_SMB5 */

#endif /* _LINUX_OBSIDIAN_CHG_H */
