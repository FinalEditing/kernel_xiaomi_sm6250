// SPDX-License-Identifier: GPL-2.0-only
/*
 * Obsidian Fast-Charge & True-Charge Engine (sm6250 / miatoll)
 *
 * Implements:
 *  1. /sys/kernel/obsidian_chg/ runtime control ABI (mode, true_charge_enabled,
 *     usb_fast_charge, custom_fcc_ma, crit_temp_c, status).
 *  2. Universal charger unlock (Stock / Fast Charge / Max Turbo) for original
 *     Xiaomi 22W-33W, 3rd-party USB-PD/PPS, QC2/3/3.5, DCP, FLOAT, and
 *     non-compliant USB cables — safely backed by PMIC hardware AICL/OVP/OCP.
 *  3. Two-Stage True-Charge Anti-Phantom Charging (Stage 1 bulk direct-CP up to
 *     4.48V IR-comp, Stage 2 safe 4.45V CV saturation down to -220mA / 250mA QG).
 *  4. Non-bypassable Critical Safety Guard (OBSIDIAN_CRIT_VOTER) for battery
 *     overheat (default 48C soft / 49C emergency stop), cold lithium-plating
 *     protection (<= 0C stop), and strict BYPASS_VOTER priority.
 *  5. Zero standby wakeups: monitor work runs ONLY while USB power is attached.
 */

#define pr_fmt(fmt) "obsidian_chg: " fmt

#include <linux/atomic.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/obsidian_chg.h>
#include <linux/pmic-voter.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "smb5-lib.h"
#include "smb5-reg.h"
#include "step-chg-jeita.h"

#define OBSIDIAN_MONITOR_PERIOD_MS	1000
#define OBSIDIAN_MONITOR_FULL_PERIOD_MS	30000
#define OBSIDIAN_MAX_FCC_33W_MA		6000
#define OBSIDIAN_MAX_FCC_18W_MA		3600
#define OBSIDIAN_MIN_CUSTOM_FCC_MA	500

/* Monotonic OV/CV adaptive taper steps (uA) — never step back up on aged cells */
static const int obsidian_ov_fcc_steps_ua[] = {
	1500000, 1200000, 1000000, 800000, 600000, 500000,
};

struct obsidian_chg_state {
	struct mutex lock;
	struct smb_charger *chg;
	struct kobject *kobj;
	struct delayed_work monitor_work;

	/* Locklessly readable configuration (written under lock) */
	atomic_t mode;			/* 0=Stock, 1=Fast, 2=Turbo */
	atomic_t true_charge;		/* 0/1 (default 1) */
	atomic_t usb_fast_charge;	/* 0/1 (default 0) */
	atomic_t custom_fcc_ma;		/* 0=auto, else 1000..board_max */
	atomic_t crit_temp_c;		/* 44..50 (default 49 -> 48 soft / 49 stop) */

	/* Locklessly readable live state */
	atomic_t usb_present;
	atomic_t charge_done;
	atomic_t guard_state;		/* enum obsidian_chg_guard_state */
	atomic_t stage;			/* enum obsidian_chg_stage */
	atomic_t qg_raw_soc;		/* 0..100 */
	atomic_t qg_msoc;		/* 0..100 */
	atomic_t qg_cc_soc;		/* 0..100 */
	atomic_t last_iterm_ma;		/* positive magnitude in mA */
	atomic_t bms_rbat_mohm;		/* BMS internal resistance (mOhm), -1 unknown */
	atomic_t bms_soh_pct;		/* BMS SOH (1..100), -1 unknown */
	atomic_t aged_cell;		/* 0/1: high-ESR or low-SOH adaptation active */
	atomic_t ov_fcc_ma;		/* Active adaptive OV/CV FCC cap (mA), 0 inactive */
	atomic_t vbus_ov;		/* 0/1: VBUS adapter surge guard active */
	atomic_t vbus_susp;		/* 0/1: USBIN suspended due to severe VBUS surge */

	/* Cached board ceiling from DTS before any runtime overrides */
	int board_max_fcc_ua;
	int board_max_fv_uv;
	int last_ocv_mv;
	bool soft_therm_latched;
	bool crit_latched;
	bool cold_latched;
	bool ov_latched;
	bool ov_cp_latched;
	bool ov_hard_latched;
	bool vbus_ov_latched;
	bool vbus_susp_latched;
	unsigned long vbus_hold_until;
	int ov_step_idx;
	unsigned long ov_step_until;
	unsigned long ov_hold_until;
	bool true_cv_applied;
};

static struct obsidian_chg_state ochg = {
	.mode = ATOMIC_INIT(OBSIDIAN_CHG_MODE_STOCK),
	.true_charge = ATOMIC_INIT(1),
	.usb_fast_charge = ATOMIC_INIT(0),
	.custom_fcc_ma = ATOMIC_INIT(0),
	.crit_temp_c = ATOMIC_INIT(OBSIDIAN_CHG_CRIT_TEMP_DEF_C),
	.usb_present = ATOMIC_INIT(0),
	.charge_done = ATOMIC_INIT(0),
	.guard_state = ATOMIC_INIT(OBSIDIAN_GUARD_OK),
	.stage = ATOMIC_INIT(OBSIDIAN_STAGE_IDLE),
	.qg_raw_soc = ATOMIC_INIT(-1),
	.qg_msoc = ATOMIC_INIT(-1),
	.qg_cc_soc = ATOMIC_INIT(-1),
	.last_iterm_ma = ATOMIC_INIT(220),
	.bms_rbat_mohm = ATOMIC_INIT(-1),
	.bms_soh_pct = ATOMIC_INIT(-1),
	.aged_cell = ATOMIC_INIT(0),
	.ov_fcc_ma = ATOMIC_INIT(0),
	.vbus_ov = ATOMIC_INIT(0),
	.vbus_susp = ATOMIC_INIT(0),
};

/* ---------- Lockless Query API ---------- */

int obsidian_chg_get_mode(void)
{
	return atomic_read(&ochg.mode);
}
EXPORT_SYMBOL(obsidian_chg_get_mode);

bool obsidian_chg_is_fast_active(void)
{
	return atomic_read(&ochg.mode) >= OBSIDIAN_CHG_MODE_FAST &&
	       atomic_read(&ochg.guard_state) == OBSIDIAN_GUARD_OK;
}
EXPORT_SYMBOL(obsidian_chg_is_fast_active);

bool obsidian_chg_is_turbo_active(void)
{
	return atomic_read(&ochg.mode) >= OBSIDIAN_CHG_MODE_TURBO &&
	       atomic_read(&ochg.guard_state) == OBSIDIAN_GUARD_OK;
}
EXPORT_SYMBOL(obsidian_chg_is_turbo_active);

bool obsidian_chg_is_true_charge_enabled(void)
{
	return atomic_read(&ochg.true_charge) != 0;
}
EXPORT_SYMBOL(obsidian_chg_is_true_charge_enabled);

bool obsidian_chg_is_true_cv_stage(void)
{
	return atomic_read(&ochg.true_charge) != 0 &&
	       atomic_read(&ochg.stage) == OBSIDIAN_STAGE_TRUE_CV;
}
EXPORT_SYMBOL(obsidian_chg_is_true_cv_stage);

bool obsidian_chg_is_cell_aged(void)
{
	return atomic_read(&ochg.aged_cell) != 0;
}
EXPORT_SYMBOL(obsidian_chg_is_cell_aged);

bool obsidian_chg_is_ov_clamp_active(void)
{
	return atomic_read(&ochg.guard_state) == OBSIDIAN_GUARD_OV_CLAMP;
}
EXPORT_SYMBOL(obsidian_chg_is_ov_clamp_active);

bool obsidian_chg_is_vbus_ov_active(void)
{
	return atomic_read(&ochg.vbus_ov) != 0 ||
	       atomic_read(&ochg.vbus_susp) != 0;
}
EXPORT_SYMBOL(obsidian_chg_is_vbus_ov_active);

bool obsidian_chg_should_force_5v_pd(void)
{
	return atomic_read(&ochg.aged_cell) != 0 ||
	       atomic_read(&ochg.ov_fcc_ma) > 0 ||
	       atomic_read(&ochg.guard_state) == OBSIDIAN_GUARD_OV_CLAMP ||
	       atomic_read(&ochg.vbus_ov) != 0 ||
	       atomic_read(&ochg.vbus_susp) != 0;
}
EXPORT_SYMBOL(obsidian_chg_should_force_5v_pd);

int obsidian_chg_get_rbat_mohm(void)
{
	return atomic_read(&ochg.bms_rbat_mohm);
}
EXPORT_SYMBOL(obsidian_chg_get_rbat_mohm);

int obsidian_chg_get_soh_pct(void)
{
	return atomic_read(&ochg.bms_soh_pct);
}
EXPORT_SYMBOL(obsidian_chg_get_soh_pct);

int obsidian_chg_get_ffc_cutoff_soc(void)
{
	if (atomic_read(&ochg.aged_cell))
		return OBSIDIAN_CHG_AGED_FFC_MAX_SOC;
	return OBSIDIAN_CHG_TRUE_CV_ENTER_SOC;
}
EXPORT_SYMBOL(obsidian_chg_get_ffc_cutoff_soc);

bool obsidian_chg_is_usb_fast_charge(void)
{
	return atomic_read(&ochg.usb_fast_charge) != 0;
}
EXPORT_SYMBOL(obsidian_chg_is_usb_fast_charge);

bool obsidian_chg_unlock_pd_limits(void)
{
	return atomic_read(&ochg.mode) >= OBSIDIAN_CHG_MODE_FAST &&
	       atomic_read(&ochg.guard_state) == OBSIDIAN_GUARD_OK &&
	       !obsidian_chg_should_force_5v_pd();
}
EXPORT_SYMBOL(obsidian_chg_unlock_pd_limits);

int obsidian_chg_get_crit_temp_dc(void)
{
	return atomic_read(&ochg.crit_temp_c) * 10;
}
EXPORT_SYMBOL(obsidian_chg_get_crit_temp_dc);

int obsidian_chg_get_soft_temp_dc(void)
{
	return (atomic_read(&ochg.crit_temp_c) - OBSIDIAN_CHG_SOFT_OFFSET_C) * 10;
}
EXPORT_SYMBOL(obsidian_chg_get_soft_temp_dc);

int obsidian_chg_get_guard_state(void)
{
	return atomic_read(&ochg.guard_state);
}
EXPORT_SYMBOL(obsidian_chg_get_guard_state);

int obsidian_chg_get_cp_cutoff_soc(int dt_cutoff_soc)
{
	if (atomic_read(&ochg.aged_cell))
		return min(dt_cutoff_soc, OBSIDIAN_CHG_AGED_FFC_MAX_SOC);
	if (atomic_read(&ochg.guard_state) != OBSIDIAN_GUARD_OK)
		return dt_cutoff_soc;
	if (obsidian_chg_is_true_cv_stage())
		return dt_cutoff_soc;
	if (atomic_read(&ochg.mode) >= OBSIDIAN_CHG_MODE_TURBO)
		return max(dt_cutoff_soc, 95);
	if (atomic_read(&ochg.mode) >= OBSIDIAN_CHG_MODE_FAST)
		return max(dt_cutoff_soc, 92);
	return dt_cutoff_soc;
}
EXPORT_SYMBOL(obsidian_chg_get_cp_cutoff_soc);

int obsidian_chg_get_true_iterm_ma(void)
{
	return OBSIDIAN_CHG_TRUE_ITERM_MA;
}
EXPORT_SYMBOL(obsidian_chg_get_true_iterm_ma);

int obsidian_chg_get_true_qg_iterm_ua(void)
{
	return OBSIDIAN_CHG_TRUE_QG_ITERM_UA;
}
EXPORT_SYMBOL(obsidian_chg_get_true_qg_iterm_ua);

int obsidian_chg_get_sdp_current_ua(int default_ua)
{
	int mode;

	if (!atomic_read(&ochg.usb_fast_charge))
		return default_ua;
	if (atomic_read(&ochg.guard_state) != OBSIDIAN_GUARD_OK)
		return default_ua;
	mode = atomic_read(&ochg.mode);
	if (mode >= OBSIDIAN_CHG_MODE_TURBO)
		return 1500000;
	return 1000000;
}
EXPORT_SYMBOL(obsidian_chg_get_sdp_current_ua);

int obsidian_chg_get_float_current_ua(int default_ua)
{
	int mode = atomic_read(&ochg.mode);

	if (atomic_read(&ochg.guard_state) != OBSIDIAN_GUARD_OK)
		return default_ua;
	if (mode >= OBSIDIAN_CHG_MODE_TURBO)
		return 2600000;
	if (mode >= OBSIDIAN_CHG_MODE_FAST)
		return 2000000;
	return default_ua;
}
EXPORT_SYMBOL(obsidian_chg_get_float_current_ua);

int obsidian_chg_get_dcp_current_ua(int default_ua)
{
	int mode = atomic_read(&ochg.mode);

	if (atomic_read(&ochg.guard_state) != OBSIDIAN_GUARD_OK)
		return default_ua;
	if (mode >= OBSIDIAN_CHG_MODE_TURBO)
		return 3000000;
	if (mode >= OBSIDIAN_CHG_MODE_FAST)
		return 2600000;
	return default_ua;
}
EXPORT_SYMBOL(obsidian_chg_get_dcp_current_ua);

int obsidian_chg_get_hvdcp2_current_ua(int default_ua)
{
	int mode = atomic_read(&ochg.mode);

	if (atomic_read(&ochg.guard_state) != OBSIDIAN_GUARD_OK)
		return default_ua;
	if (mode >= OBSIDIAN_CHG_MODE_TURBO)
		return 2600000;
	if (mode >= OBSIDIAN_CHG_MODE_FAST)
		return 2200000;
	return default_ua;
}
EXPORT_SYMBOL(obsidian_chg_get_hvdcp2_current_ua);

void obsidian_chg_update_qg_soc(int raw_soc, int msoc, int cc_soc)
{
	if (raw_soc >= 0 && raw_soc <= 100)
		atomic_set(&ochg.qg_raw_soc, raw_soc);
	if (msoc >= 0 && msoc <= 100)
		atomic_set(&ochg.qg_msoc, msoc);
	if (cc_soc >= 0 && cc_soc <= 100)
		atomic_set(&ochg.qg_cc_soc, cc_soc);
}
EXPORT_SYMBOL(obsidian_chg_update_qg_soc);

/* ---------- Internal Helpers (must be called under ochg.lock) ---------- */

static const char *obsidian_guard_str(int g)
{
	switch (g) {
	case OBSIDIAN_GUARD_SOFT_THERM:	return "SOFT_THERM";
	case OBSIDIAN_GUARD_CRIT_STOP:	return "CRIT_STOP";
	case OBSIDIAN_GUARD_COLD_STOP:	return "COLD_STOP";
	case OBSIDIAN_GUARD_BYPASS:	return "BYPASS";
	case OBSIDIAN_GUARD_OV_CLAMP:	return "OV_CLAMP";
	default:			return "OK";
	}
}

static const char *obsidian_stage_str(int s)
{
	switch (s) {
	case OBSIDIAN_STAGE_BULK:	return "STAGE1_BULK";
	case OBSIDIAN_STAGE_TRUE_CV:	return "STAGE2_TRUE_CV";
	default:			return "IDLE";
	}
}

static const char *obsidian_charger_type_str(enum power_supply_type t)
{
	switch (t) {
	case POWER_SUPPLY_TYPE_USB:		return "USB_SDP";
	case POWER_SUPPLY_TYPE_USB_DCP:		return "USB_DCP";
	case POWER_SUPPLY_TYPE_USB_CDP:		return "USB_CDP";
	case POWER_SUPPLY_TYPE_USB_ACA:		return "USB_ACA";
	case POWER_SUPPLY_TYPE_USB_FLOAT:	return "USB_FLOAT";
	case POWER_SUPPLY_TYPE_USB_HVDCP:	return "QC2";
	case POWER_SUPPLY_TYPE_USB_HVDCP_3:	return "QC3";
	case POWER_SUPPLY_TYPE_USB_HVDCP_3P5:	return "QC3.5";
	case POWER_SUPPLY_TYPE_USB_PD:		return "USB_PD";
	case POWER_SUPPLY_TYPE_WIRELESS:	return "WIRELESS";
	default:				return "NONE";
	}
}

static int obsidian_get_board_max_fcc_ua(struct smb_charger *chg)
{
	if (ochg.board_max_fcc_ua > 0)
		return ochg.board_max_fcc_ua;
	if (chg && chg->batt_profile_fcc_ua > 0)
		return chg->batt_profile_fcc_ua;
	return board_33w_supported ? 5900000 : 3600000;
}

static int obsidian_get_board_max_fv_uv(struct smb_charger *chg)
{
	if (ochg.board_max_fv_uv > 0)
		return ochg.board_max_fv_uv;
	if (chg && chg->batt_profile_fv_uv > 0)
		return chg->batt_profile_fv_uv;
	return 4480000;
}

static inline void obsidian_unvote_if_enabled(struct votable *votable,
					      const char *client)
{
	if (votable && is_client_vote_enabled(votable, client))
		vote(votable, client, false, 0);
}

static inline void obsidian_vote_if_changed(struct votable *votable,
					    const char *client, int val)
{
	if (!votable)
		return;
	if (!is_client_vote_enabled(votable, client) ||
	    get_client_vote(votable, client) != val)
		vote(votable, client, true, val);
}

static bool obsidian_refresh_bms_health_locked(struct smb_charger *chg,
					       int *rbat_mohm_out,
					       int *soh_pct_out,
					       int *ocv_mv_out)
{
	union power_supply_propval pval = { 0 };
	int rbat = atomic_read(&ochg.bms_rbat_mohm);
	int soh = atomic_read(&ochg.bms_soh_pct);
	int ocv = ochg.last_ocv_mv;
	bool prev_aged = atomic_read(&ochg.aged_cell) != 0;
	bool aged;

	if (chg) {
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_RESISTANCE, &pval) == 0 &&
		    pval.intval > 0 && pval.intval < 2000000) {
			rbat = pval.intval / 1000;
			atomic_set(&ochg.bms_rbat_mohm, rbat);
		}
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_SOH, &pval) == 0 &&
		    pval.intval >= 1 && pval.intval <= 100) {
			soh = pval.intval;
			atomic_set(&ochg.bms_soh_pct, soh);
		}
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_VOLTAGE_OCV, &pval) == 0 &&
		    pval.intval >= 2500000 && pval.intval <= 4700000) {
			ocv = pval.intval / 1000;
			ochg.last_ocv_mv = ocv;
		}
	}

	aged = (rbat >= OBSIDIAN_CHG_HIGH_ESR_MOHM) ||
	       (soh > 0 && soh <= OBSIDIAN_CHG_LOW_SOH_PCT);
	atomic_set(&ochg.aged_cell, aged ? 1 : 0);

	if (aged != prev_aged)
		pr_info("cell health mode changed: aged=%d rbat=%dmOhm soh=%d%% ocv=%dmV\n",
			aged ? 1 : 0, rbat, soh, ocv);

	if (rbat_mohm_out)
		*rbat_mohm_out = rbat;
	if (soh_pct_out)
		*soh_pct_out = soh;
	if (ocv_mv_out)
		*ocv_mv_out = ocv;

	return aged;
}

static int obsidian_compute_ir_safe_fcc_ua(int rbat_mohm, int ocv_mv, int cap_ua)
{
	int headroom_mv;
	s64 budget_ua;

	if (rbat_mohm < 80 || ocv_mv < 3400)
		return cap_ua;
	if (ocv_mv >= 4445)
		return min(cap_ua, OBSIDIAN_CHG_OV_MIN_FCC_UA);

	headroom_mv = 4445 - ocv_mv;
	budget_ua = div_s64((s64)headroom_mv * 1000000LL, rbat_mohm);
	return clamp_t(int, (int)budget_ua,
		       min(cap_ua, OBSIDIAN_CHG_OV_MIN_FCC_UA), cap_ua);
}

static void obsidian_clear_custom_votes(struct smb_charger *chg)
{
	if (!chg)
		return;
	obsidian_unvote_if_enabled(chg->fcc_votable, OBSIDIAN_CRIT_VOTER);
	obsidian_unvote_if_enabled(chg->fcc_votable, OBSIDIAN_CUSTOM_FCC_VOTER);
	obsidian_unvote_if_enabled(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER);
	obsidian_unvote_if_enabled(chg->usb_icl_votable, OBSIDIAN_CRIT_VOTER);
	obsidian_unvote_if_enabled(chg->chg_disable_votable, OBSIDIAN_CRIT_VOTER);
	if (!chg->cp_disable_votable)
		chg->cp_disable_votable = find_votable("CP_DISABLE");
	obsidian_unvote_if_enabled(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER);
}

static void obsidian_apply_icl_for_adapter(struct smb_charger *chg, int mode)
{
	int target_icl = -1;

	if (!chg || !chg->usb_icl_votable)
		return;

	/* Never interfere with PD negotiated ICL via SW_ICL_MAX_VOTER */
	if (chg->pd_active) {
		obsidian_unvote_if_enabled(chg->usb_icl_votable, THERMAL_DAEMON_VOTER);
		obsidian_unvote_if_enabled(chg->usb_icl_votable, THERMAL_THROTTLE_VOTER);
		obsidian_unvote_if_enabled(chg->usb_icl_votable, PD_VERIFED_VOTER);
		return;
	}

	switch (chg->real_charger_type) {
	case POWER_SUPPLY_TYPE_USB:
		if (atomic_read(&ochg.usb_fast_charge)) {
			target_icl = obsidian_chg_get_sdp_current_ua(SDP_CURRENT_UA);
			obsidian_unvote_if_enabled(chg->usb_icl_votable, USB_PSY_VOTER);
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_FLOAT:
		if (mode >= OBSIDIAN_CHG_MODE_FAST) {
			target_icl = obsidian_chg_get_float_current_ua(FLOAT_CURRENT_UA);
			obsidian_unvote_if_enabled(chg->usb_icl_votable, USB_PSY_VOTER);
			obsidian_unvote_if_enabled(chg->usb_icl_votable, DCP_VOTER);
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_DCP:
		if (mode >= OBSIDIAN_CHG_MODE_FAST) {
			target_icl = obsidian_chg_get_dcp_current_ua(DCP_CURRENT_UA);
			obsidian_unvote_if_enabled(chg->usb_icl_votable, DCP_VOTER);
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_CDP:
		if (mode >= OBSIDIAN_CHG_MODE_FAST) {
			target_icl = (mode >= OBSIDIAN_CHG_MODE_TURBO) ? 2400000 : 2000000;
			obsidian_unvote_if_enabled(chg->usb_icl_votable, USB_PSY_VOTER);
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_HVDCP:
		if (mode >= OBSIDIAN_CHG_MODE_FAST) {
			target_icl = obsidian_chg_get_hvdcp2_current_ua(HVDCP2_CURRENT_UA);
			if (mode == OBSIDIAN_CHG_MODE_FAST) {
				vote(chg->usb_icl_votable, HVDCP2_ICL_VOTER, true, target_icl);
				vote(chg->usb_icl_votable, QC2_UNSUPPORTED_VOTER, true, target_icl);
			} else {
				obsidian_unvote_if_enabled(chg->usb_icl_votable, HVDCP2_ICL_VOTER);
				obsidian_unvote_if_enabled(chg->usb_icl_votable, QC2_UNSUPPORTED_VOTER);
			}
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_HVDCP_3:
		if (mode >= OBSIDIAN_CHG_MODE_FAST) {
			target_icl = (mode >= OBSIDIAN_CHG_MODE_TURBO) ? 3200000 : 3000000;
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true, target_icl);
			if (mode >= OBSIDIAN_CHG_MODE_TURBO)
				obsidian_unvote_if_enabled(chg->usb_icl_votable,
							   QC_A_CP_ICL_MAX_VOTER);
			else
				vote(chg->usb_icl_votable, QC_A_CP_ICL_MAX_VOTER, true, 2600000);
		}
		break;
	case POWER_SUPPLY_TYPE_USB_HVDCP_3P5:
		if (mode >= OBSIDIAN_CHG_MODE_FAST)
			vote(chg->usb_icl_votable, SW_ICL_MAX_VOTER, true,
			     HVDCP3p5_40W_CURRENT_UA);
		break;
	default:
		break;
	}

	if (mode >= OBSIDIAN_CHG_MODE_FAST) {
		obsidian_unvote_if_enabled(chg->usb_icl_votable, THERMAL_DAEMON_VOTER);
		obsidian_unvote_if_enabled(chg->usb_icl_votable, THERMAL_THROTTLE_VOTER);
		/* Unlock non-compliant clone cables safely (AICL protects adapter) */
		if (mode >= OBSIDIAN_CHG_MODE_TURBO) {
			obsidian_unvote_if_enabled(chg->usb_icl_votable, CC_UN_COMPLIANT_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, CC_UN_COMPLIANT_VOTER);
		} else if (is_client_vote_enabled(chg->usb_icl_votable, CC_UN_COMPLIANT_VOTER)) {
			vote(chg->usb_icl_votable, CC_UN_COMPLIANT_VOTER, true, 2400000);
			vote(chg->fcc_votable, CC_UN_COMPLIANT_VOTER, true, 2400000);
		}
	}
}

static void obsidian_chg_evaluate_locked(void)
{
	struct smb_charger *chg = ochg.chg;
	union power_supply_propval pval = { 0 };
	int mode = atomic_read(&ochg.mode);
	bool true_chg = atomic_read(&ochg.true_charge) != 0;
	int custom_ma = atomic_read(&ochg.custom_fcc_ma);
	int crit_dc = atomic_read(&ochg.crit_temp_c) * 10;
	int soft_dc = (atomic_read(&ochg.crit_temp_c) - OBSIDIAN_CHG_SOFT_OFFSET_C) * 10;
	int resume_dc = (atomic_read(&ochg.crit_temp_c) - OBSIDIAN_CHG_HYST_C) * 10;
	int batt_temp = 250, batt_mv = 4000, batt_soc = 50, raw_soc = 50;
	int vbus_mv = 0;
	int rbat_mohm = -1, soh_pct = -1, ocv_mv = 0;
	int usb_pres = 0, guard = OBSIDIAN_GUARD_OK, stage = OBSIDIAN_STAGE_IDLE;
	int board_fcc_ua, board_fv_uv;
	bool bypass_active = false, chg_done = false, aged_cell = false;

	if (!chg)
		return;

	if (!chg->cp_disable_votable)
		chg->cp_disable_votable = find_votable("CP_DISABLE");

	if (smblib_get_prop_usb_present(chg, &pval) == 0)
		usb_pres = !!pval.intval;
	atomic_set(&ochg.usb_present, usb_pres);

	if (!usb_pres) {
		ochg.soft_therm_latched = false;
		ochg.crit_latched = false;
		ochg.cold_latched = false;
		ochg.ov_latched = false;
		ochg.ov_cp_latched = false;
		ochg.ov_hard_latched = false;
		ochg.vbus_ov_latched = false;
		ochg.vbus_susp_latched = false;
		ochg.vbus_hold_until = 0;
		ochg.ov_step_idx = 0;
		ochg.ov_step_until = 0;
		ochg.ov_hold_until = 0;
		ochg.true_cv_applied = false;
		atomic_set(&ochg.ov_fcc_ma, 0);
		atomic_set(&ochg.vbus_ov, 0);
		atomic_set(&ochg.vbus_susp, 0);
		atomic_set(&ochg.charge_done, 0);
		atomic_set(&ochg.guard_state, OBSIDIAN_GUARD_OK);
		atomic_set(&ochg.stage, OBSIDIAN_STAGE_IDLE);
		obsidian_refresh_bms_health_locked(chg, NULL, NULL, NULL);
		obsidian_clear_custom_votes(chg);
		return;
	}

	if (smblib_get_prop_usb_voltage_now(chg, &pval) == 0)
		vbus_mv = pval.intval / 1000;
	if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_TEMP, &pval) == 0)
		batt_temp = pval.intval;
	if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pval) == 0)
		batt_mv = pval.intval / 1000;
	if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_CAPACITY, &pval) == 0)
		batt_soc = pval.intval;
	aged_cell = obsidian_refresh_bms_health_locked(chg, &rbat_mohm,
						       &soh_pct, &ocv_mv);

	raw_soc = atomic_read(&ochg.qg_raw_soc);
	if (raw_soc < 0)
		raw_soc = batt_soc;

	board_fcc_ua = obsidian_get_board_max_fcc_ua(chg);
	board_fv_uv = obsidian_get_board_max_fv_uv(chg);

	/* 0. VBUS Adapter Surge / OVLO-Mitigation Guard (all cells & modes) */
	{
		static unsigned long vbus_last_log_jiffies;
		bool prev_vbus_ov = ochg.vbus_ov_latched;
		bool prev_vbus_susp = ochg.vbus_susp_latched;

		if (vbus_mv >= OBSIDIAN_CHG_VBUS_SUSP_MV) {
			ochg.vbus_ov_latched = true;
			ochg.vbus_susp_latched = true;
			ochg.vbus_hold_until = jiffies +
				msecs_to_jiffies(OBSIDIAN_CHG_VBUS_HOLD_MS);
		} else if (vbus_mv >= OBSIDIAN_CHG_VBUS_HARD_OV_MV) {
			ochg.vbus_ov_latched = true;
			ochg.vbus_hold_until = jiffies +
				msecs_to_jiffies(OBSIDIAN_CHG_VBUS_HOLD_MS);
		} else if ((ochg.vbus_ov_latched || ochg.vbus_susp_latched) &&
			   vbus_mv <= OBSIDIAN_CHG_VBUS_CLEAR_MV &&
			   time_after_eq(jiffies, ochg.vbus_hold_until)) {
			ochg.vbus_ov_latched = false;
			ochg.vbus_susp_latched = false;
		}

		atomic_set(&ochg.vbus_ov, ochg.vbus_ov_latched ? 1 : 0);
		atomic_set(&ochg.vbus_susp, ochg.vbus_susp_latched ? 1 : 0);

		if (ochg.vbus_susp_latched) {
			if (!prev_vbus_susp)
				pr_warn("VBUS surge suspend: vbus=%dmV (isolating USBIN before OVLO)\n",
					vbus_mv);
			obsidian_vote_if_changed(chg->chg_disable_votable,
						 OBSIDIAN_CRIT_VOTER, 0);
			obsidian_vote_if_changed(chg->cp_disable_votable,
						 OBSIDIAN_CRIT_VOTER, 0);
			obsidian_vote_if_changed(chg->usb_icl_votable,
						 OBSIDIAN_CRIT_VOTER, 0);
			atomic_set(&ochg.guard_state, OBSIDIAN_GUARD_OV_CLAMP);
			atomic_set(&ochg.stage, OBSIDIAN_STAGE_IDLE);
			return;
		}

		if (ochg.vbus_ov_latched) {
			if (!prev_vbus_ov ||
			    time_after(jiffies, vbus_last_log_jiffies + msecs_to_jiffies(30000))) {
				pr_warn("VBUS surge guard active: vbus=%dmV (clamping FCC/ICL to 500mA)\n",
					vbus_mv);
				vbus_last_log_jiffies = jiffies;
			}
			if (chg->support_ffc && smblib_get_fastcharge_mode(chg) == 1)
				smblib_set_fastcharge_mode(chg, false);
			obsidian_vote_if_changed(chg->cp_disable_votable,
						 OBSIDIAN_CRIT_VOTER, 0);
			obsidian_vote_if_changed(chg->fcc_votable,
						 OBSIDIAN_CRIT_VOTER, 500000);
			obsidian_vote_if_changed(chg->usb_icl_votable,
						 OBSIDIAN_CRIT_VOTER, 500000);
			obsidian_vote_if_changed(chg->fv_votable,
						 OBSIDIAN_TRUE_CV_VOTER,
						 OBSIDIAN_CHG_TRUE_CV_FV_UV);
			atomic_set(&ochg.guard_state, OBSIDIAN_GUARD_OV_CLAMP);
			atomic_set(&ochg.stage, OBSIDIAN_STAGE_TRUE_CV);
			return;
		}

		if (prev_vbus_ov || prev_vbus_susp)
			pr_info("VBUS surge guard cleared: vbus=%dmV\n", vbus_mv);

		/*
		 * Cap USB_ICL when aged_cell/OV_CLAMP triggers 5V PD protection so
		 * PD/QC sources never pull >2.0A (or >1.8A if VBUS >5.8V).
		 */
		if (aged_cell || ochg.ov_latched) {
			int safe_icl_ua = (vbus_mv >= OBSIDIAN_CHG_VBUS_SOFT_OV_MV)
				? 1800000 : (OBSIDIAN_CHG_SAFE_PD_MAX_MA * 1000);

			obsidian_vote_if_changed(chg->usb_icl_votable,
						 OBSIDIAN_CRIT_VOTER, safe_icl_ua);
			if (vbus_mv >= OBSIDIAN_CHG_VBUS_SOFT_OV_MV &&
			    time_after(jiffies, vbus_last_log_jiffies + msecs_to_jiffies(60000))) {
				pr_info("PD 5V spike guard active: vbus=%dmV icl=%dmA aged=%d ov=%d\n",
					vbus_mv, safe_icl_ua / 1000, aged_cell ? 1 : 0,
					ochg.ov_latched ? 1 : 0);
				vbus_last_log_jiffies = jiffies;
			}
		} else {
			obsidian_unvote_if_enabled(chg->usb_icl_votable,
						   OBSIDIAN_CRIT_VOTER);
		}
	}

	/* 1. BYPASS_VOTER always takes highest priority */
	if (chg->chg_disable_votable &&
	    is_client_vote_enabled(chg->chg_disable_votable, BYPASS_VOTER))
		bypass_active = true;

	/* 2. Critical Hard-Safety Thermal & Cold Guards (NON-BYPASSABLE) */
	if (batt_temp >= crit_dc)
		ochg.crit_latched = true;
	else if (ochg.crit_latched && batt_temp <= resume_dc)
		ochg.crit_latched = false;

	if (batt_temp >= soft_dc)
		ochg.soft_therm_latched = true;
	else if (ochg.soft_therm_latched &&
		 batt_temp <= (soft_dc - OBSIDIAN_CHG_SOFT_HYST_DC))
		ochg.soft_therm_latched = false;

	if (batt_temp <= OBSIDIAN_CHG_COLD_STOP_DC)
		ochg.cold_latched = true;
	else if (ochg.cold_latched && batt_temp >= OBSIDIAN_CHG_COLD_RESUME_DC)
		ochg.cold_latched = false;

	if (bypass_active) {
		guard = OBSIDIAN_GUARD_BYPASS;
	} else if (ochg.crit_latched) {
		guard = OBSIDIAN_GUARD_CRIT_STOP;
	} else if (ochg.cold_latched) {
		guard = OBSIDIAN_GUARD_COLD_STOP;
	} else if (ochg.soft_therm_latched) {
		guard = OBSIDIAN_GUARD_SOFT_THERM;
	} else {
		guard = OBSIDIAN_GUARD_OK;
	}
	atomic_set(&ochg.guard_state, guard);

	/* Apply emergency hard cutoffs immediately */
	if (guard == OBSIDIAN_GUARD_CRIT_STOP || guard == OBSIDIAN_GUARD_COLD_STOP) {
		if (chg->chg_disable_votable)
			vote(chg->chg_disable_votable, OBSIDIAN_CRIT_VOTER, true, 0);
		if (chg->cp_disable_votable)
			vote(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, true, 0);
		atomic_set(&ochg.stage, OBSIDIAN_STAGE_IDLE);
		return;
	}

	obsidian_unvote_if_enabled(chg->chg_disable_votable, OBSIDIAN_CRIT_VOTER);

	if (guard == OBSIDIAN_GUARD_BYPASS) {
		atomic_set(&ochg.charge_done, 0);
		atomic_set(&ochg.stage, OBSIDIAN_STAGE_IDLE);
		return;
	}

	/* Soft thermal step-down with hysteresis (default enter 45C, exit 43C) */
	if (guard == OBSIDIAN_GUARD_SOFT_THERM) {
		int soft_fcc = aged_cell
			? 1000000
			: min(1800000, max(1500000, board_fcc_ua / 2));
		int cur_ov_ma = atomic_read(&ochg.ov_fcc_ma);

		if (cur_ov_ma > 0)
			soft_fcc = min(soft_fcc, cur_ov_ma * 1000);
		if (aged_cell)
			soft_fcc = obsidian_compute_ir_safe_fcc_ua(rbat_mohm, ocv_mv, soft_fcc);
		if (custom_ma >= OBSIDIAN_MIN_CUSTOM_FCC_MA)
			soft_fcc = min(soft_fcc, custom_ma * 1000);

		if (chg->support_ffc && smblib_get_fastcharge_mode(chg) == 1)
			smblib_set_fastcharge_mode(chg, false);
		obsidian_vote_if_changed(chg->fcc_votable, OBSIDIAN_CRIT_VOTER, soft_fcc);
		obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
		obsidian_vote_if_changed(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER,
					 OBSIDIAN_CHG_TRUE_CV_FV_UV);
		atomic_set(&ochg.stage, OBSIDIAN_STAGE_TRUE_CV);
		return;
	}

	/* Cold slow-charge lithium-plating guard (0C..5C) */
	if (batt_temp <= OBSIDIAN_CHG_COLD_MIN_DC) {
		obsidian_vote_if_changed(chg->fcc_votable, OBSIDIAN_CRIT_VOTER, 500000);
		obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
	} else if (batt_temp <= OBSIDIAN_CHG_COLD_SLOW_DC) {
		obsidian_vote_if_changed(chg->fcc_votable, OBSIDIAN_CRIT_VOTER, 1000000);
		obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
	} else {
		if (!ochg.ov_latched && !aged_cell)
			obsidian_unvote_if_enabled(chg->fcc_votable, OBSIDIAN_CRIT_VOTER);
		if (!ochg.ov_cp_latched && !ochg.ov_latched &&
		    !(aged_cell && (rbat_mohm >= OBSIDIAN_CHG_CP_OFF_ESR_MOHM ||
				    batt_mv >= OBSIDIAN_CHG_AGED_FFC_MAX_MV)))
			obsidian_unvote_if_enabled(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER);
	}

	/*
	 * 2.5. Quiesce cleanly at 100% / TERMINATE_CHARGE so we never fight
	 * SMB5 BSM mode, CHG_TERMINATION_WA, or pl_fv_vote_callback recharge.
	 */
	if (smblib_get_prop_batt_charge_done(chg, &pval) == 0 && pval.intval)
		chg_done = true;
	else if (smblib_get_prop_batt_status(chg, &pval) == 0 &&
		 pval.intval == POWER_SUPPLY_STATUS_FULL)
		chg_done = true;
	atomic_set(&ochg.charge_done, chg_done ? 1 : 0);

	if (chg_done) {
		atomic_set(&ochg.stage, OBSIDIAN_STAGE_TRUE_CV);
		if (chg->support_ffc && smblib_get_fastcharge_mode(chg) == 1)
			smblib_set_fastcharge_mode(chg, false);
		if (true_chg && chg->fv_votable) {
			if (!is_client_vote_enabled(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER))
				vote(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER, true,
				     OBSIDIAN_CHG_TRUE_CV_FV_UV);
			if (get_client_vote(chg->fv_votable, BATT_PROFILE_VOTER) !=
			    OBSIDIAN_CHG_TRUE_CV_FV_UV)
				vote(chg->fv_votable, BATT_PROFILE_VOTER, true,
				     OBSIDIAN_CHG_TRUE_CV_FV_UV);
		} else if (!true_chg) {
			obsidian_unvote_if_enabled(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER);
		}
		return;
	}

	/* 3. Two-Stage True-Charge State Machine */
	if (true_chg) {
		int prev_stage = atomic_read(&ochg.stage);
		int cv_enter_soc = aged_cell ? OBSIDIAN_CHG_AGED_FFC_MAX_SOC
					     : OBSIDIAN_CHG_TRUE_CV_ENTER_SOC;
		int cv_enter_mv = aged_cell ? OBSIDIAN_CHG_AGED_FFC_MAX_MV
					    : OBSIDIAN_CHG_TRUE_CV_ENTER_MV;

		if (prev_stage == OBSIDIAN_STAGE_TRUE_CV) {
			if (raw_soc <= (cv_enter_soc - 4) &&
			    batt_mv <= OBSIDIAN_CHG_TRUE_CV_EXIT_MV)
				stage = OBSIDIAN_STAGE_BULK;
			else
				stage = OBSIDIAN_STAGE_TRUE_CV;
		} else {
			if (raw_soc >= cv_enter_soc ||
			    batt_soc >= cv_enter_soc ||
			    batt_mv >= cv_enter_mv ||
			    batt_mv >= OBSIDIAN_CHG_OV_BULK_EXIT_MV)
				stage = OBSIDIAN_STAGE_TRUE_CV;
			else
				stage = OBSIDIAN_STAGE_BULK;
		}
	} else {
		stage = OBSIDIAN_STAGE_BULK;
	}
	atomic_set(&ochg.stage, stage);

	/*
	 * Terminal-voltage overshoot protection with monotonic adaptive CV taper.
	 * Steps FCC strictly downward (1500->1200->1000->800->600->500mA) and
	 * combines with Ohm's-law IR budgeting on aged/high-ESR cells so charging
	 * settles smoothly at 4.45V instead of bouncing 1000<->1500mA.
	 */
	{
		static unsigned long ov_last_log_jiffies;
		const int max_step = ARRAY_SIZE(obsidian_ov_fcc_steps_ua) - 1;
		bool prev_ov = ochg.ov_latched;
		bool prev_cp_latch = ochg.ov_cp_latched;
		int prev_step = ochg.ov_step_idx;

		if (batt_mv >= OBSIDIAN_CHG_OV_HARD_CLAMP_MV) {
			ochg.ov_latched = true;
			ochg.ov_cp_latched = true;
			ochg.ov_hard_latched = true;
			ochg.ov_hold_until = jiffies + msecs_to_jiffies(30000);
			if (ochg.ov_step_idx < 2) {
				ochg.ov_step_idx = 2; /* <= 1000mA immediately */
				ochg.ov_step_until = jiffies +
					msecs_to_jiffies(OBSIDIAN_CHG_OV_STEP_DWELL_MS);
			} else if (time_after_eq(jiffies, ochg.ov_step_until) &&
				   ochg.ov_step_idx < max_step) {
				ochg.ov_step_idx++;
				ochg.ov_step_until = jiffies +
					msecs_to_jiffies(OBSIDIAN_CHG_OV_STEP_DWELL_MS);
			}
		} else if ((stage == OBSIDIAN_STAGE_TRUE_CV || aged_cell) &&
			   batt_mv >= OBSIDIAN_CHG_OV_CV_CLAMP_MV) {
			if (!ochg.ov_latched) {
				ochg.ov_latched = true;
				ochg.ov_cp_latched = true;
				ochg.ov_step_idx = (aged_cell && rbat_mohm >= OBSIDIAN_CHG_SEVERE_ESR_MOHM) ? 1 : 0;
				ochg.ov_step_until = jiffies +
					msecs_to_jiffies(OBSIDIAN_CHG_OV_STEP_DWELL_MS);
			} else if (time_after_eq(jiffies, ochg.ov_step_until) &&
				   ochg.ov_step_idx < max_step) {
				ochg.ov_step_idx++;
				ochg.ov_step_until = jiffies +
					msecs_to_jiffies(OBSIDIAN_CHG_OV_STEP_DWELL_MS);
			}
			ochg.ov_hold_until = jiffies + msecs_to_jiffies(30000);
		} else if (ochg.ov_latched && aged_cell &&
			   batt_mv >= OBSIDIAN_CHG_OV_PROACTIVE_MV &&
			   time_after_eq(jiffies, ochg.ov_step_until) &&
			   ochg.ov_step_idx < max_step) {
			ochg.ov_step_idx++;
			ochg.ov_step_until = jiffies +
				msecs_to_jiffies(OBSIDIAN_CHG_OV_STEP_DWELL_MS);
		} else if (ochg.ov_latched && !aged_cell &&
			   batt_mv <= OBSIDIAN_CHG_OV_CLEAR_MV &&
			   time_after_eq(jiffies, ochg.ov_hold_until)) {
			if (ochg.ov_hard_latched) {
				ochg.ov_hard_latched = false;
				if (ochg.ov_step_idx > 1)
					ochg.ov_step_idx = 1; /* hold 1200mA, avoid 1500mA re-spike */
				pr_info("OV adaptive taper hold: vbat=%dmV fcc=%dmA\n",
					batt_mv, obsidian_ov_fcc_steps_ua[ochg.ov_step_idx] / 1000);
			} else if (!ochg.ov_cp_latched) {
				ochg.ov_latched = false;
				ochg.ov_step_idx = 0;
			}
		}

		if (ochg.ov_step_idx != prev_step && ochg.ov_latched)
			pr_info("OV adaptive taper step: idx=%d fcc=%dmA vbat=%dmV rbat=%dmOhm\n",
				ochg.ov_step_idx,
				obsidian_ov_fcc_steps_ua[ochg.ov_step_idx] / 1000,
				batt_mv, rbat_mohm);

		if (!prev_cp_latch && ochg.ov_cp_latched) {
			obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
			pr_info("OV CP latch set: disabling charge pump for session (vbat=%dmV)\n",
				batt_mv);
		}

		if (prev_ov && !ochg.ov_latched)
			pr_info("OV clamp cleared: vbat=%dmV\n", batt_mv);

		if (ochg.ov_latched) {
			int ov_fcc_ua = obsidian_ov_fcc_steps_ua[ochg.ov_step_idx];

			if (aged_cell)
				ov_fcc_ua = obsidian_compute_ir_safe_fcc_ua(rbat_mohm, ocv_mv,
									    ov_fcc_ua);
			if (batt_temp <= OBSIDIAN_CHG_COLD_MIN_DC)
				ov_fcc_ua = min(ov_fcc_ua, 500000);
			else if (batt_temp <= OBSIDIAN_CHG_COLD_SLOW_DC)
				ov_fcc_ua = min(ov_fcc_ua, 1000000);
			if (custom_ma >= OBSIDIAN_MIN_CUSTOM_FCC_MA)
				ov_fcc_ua = min(ov_fcc_ua, custom_ma * 1000);

			atomic_set(&ochg.ov_fcc_ma, ov_fcc_ua / 1000);
			stage = OBSIDIAN_STAGE_TRUE_CV;
			guard = OBSIDIAN_GUARD_OV_CLAMP;
			atomic_set(&ochg.guard_state, guard);
			atomic_set(&ochg.stage, stage);
			if (chg->support_ffc && smblib_get_fastcharge_mode(chg) == 1)
				smblib_set_fastcharge_mode(chg, false);
			obsidian_vote_if_changed(chg->fcc_votable, OBSIDIAN_CRIT_VOTER, ov_fcc_ua);
			obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
			obsidian_vote_if_changed(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER,
						 OBSIDIAN_CHG_TRUE_CV_FV_UV);
			obsidian_vote_if_changed(chg->fv_votable, BATT_PROFILE_VOTER,
						 OBSIDIAN_CHG_TRUE_CV_FV_UV);
			if (!ochg.true_cv_applied) {
				smb5_config_iterm(chg, OBSIDIAN_CHG_TRUE_ITERM_MA, 0);
				atomic_set(&ochg.last_iterm_ma, -OBSIDIAN_CHG_TRUE_ITERM_MA);
				ochg.true_cv_applied = true;
			}
			if (!prev_ov ||
			    time_after(jiffies, ov_last_log_jiffies + msecs_to_jiffies(60000))) {
				pr_info("OV clamp active: vbat=%dmV ocv=%dmV rbat=%dmOhm fcc=%dmA\n",
					batt_mv, ocv_mv, rbat_mohm, ov_fcc_ua / 1000);
				ov_last_log_jiffies = jiffies;
			}
			return;
		}
		atomic_set(&ochg.ov_fcc_ma, 0);
	}

	/*
	 * Keep BATT_PROFILE_VOTER at 4.45V rated ceiling outside active
	 * Stage 1 FFC so end-of-charge never drives 4.48V unnecessarily.
	 * Do not override DYNAMIC_FV_VOTER here (respect aging control).
	 */
	/* Proactive IR-aware FCC/CP/FFC protection for aged or high-ESR cells */
	if (aged_cell) {
		int aged_cap = (rbat_mohm >= OBSIDIAN_CHG_SEVERE_ESR_MOHM)
			       ? OBSIDIAN_CHG_SEVERE_BULK_FCC_UA
			       : OBSIDIAN_CHG_AGED_BULK_FCC_UA;
		int safe_ua = obsidian_compute_ir_safe_fcc_ua(rbat_mohm, ocv_mv,
							       aged_cap);

		if (batt_temp <= OBSIDIAN_CHG_COLD_MIN_DC)
			safe_ua = min(safe_ua, 500000);
		else if (batt_temp <= OBSIDIAN_CHG_COLD_SLOW_DC)
			safe_ua = min(safe_ua, 1000000);
		if (chg->support_ffc && smblib_get_fastcharge_mode(chg) == 1)
			smblib_set_fastcharge_mode(chg, false);
		obsidian_vote_if_changed(chg->fcc_votable, OBSIDIAN_CRIT_VOTER, safe_ua);
		if (rbat_mohm >= OBSIDIAN_CHG_CP_OFF_ESR_MOHM ||
		    batt_mv >= OBSIDIAN_CHG_AGED_FFC_MAX_MV)
			obsidian_vote_if_changed(chg->cp_disable_votable, OBSIDIAN_CRIT_VOTER, 0);
		obsidian_vote_if_changed(chg->fv_votable, BATT_PROFILE_VOTER,
					 OBSIDIAN_CHG_TRUE_CV_FV_UV);
	} else if (true_chg && chg->fv_votable) {
		int ffc_on = chg->support_ffc &&
			     smblib_get_fastcharge_mode(chg) == 1;
		int target_fv = (stage == OBSIDIAN_STAGE_BULK && ffc_on)
				? board_fv_uv : OBSIDIAN_CHG_TRUE_CV_FV_UV;

		if (get_client_vote(chg->fv_votable, BATT_PROFILE_VOTER) != target_fv)
			vote(chg->fv_votable, BATT_PROFILE_VOTER, true, target_fv);
	}

	/* Apply Stage 2 True-CV saturation (4.45V safe FV + -220mA hardware iterm) */
	if (stage == OBSIDIAN_STAGE_TRUE_CV) {
		if (chg->fv_votable)
			vote(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER, true,
			     OBSIDIAN_CHG_TRUE_CV_FV_UV);
		if (!ochg.true_cv_applied) {
			/* Disable FFC cleanly on Stage 2 entry instead of at 100% */
			if (chg->support_ffc &&
			    smblib_get_fastcharge_mode(chg) == 1)
				smblib_set_fastcharge_mode(chg, false);
			smb5_config_iterm(chg, OBSIDIAN_CHG_TRUE_ITERM_MA, 0);
			atomic_set(&ochg.last_iterm_ma, -OBSIDIAN_CHG_TRUE_ITERM_MA);
			ochg.true_cv_applied = true;
		}
	} else {
		obsidian_unvote_if_enabled(chg->fv_votable, OBSIDIAN_TRUE_CV_VOTER);
		if (ochg.true_cv_applied) {
			int restore_iterm = chg->chg_term_current_thresh_hi_from_dts;

			if (restore_iterm == 0)
				restore_iterm = OBSIDIAN_CHG_TRUE_ITERM_MA;
			smb5_config_iterm(chg, restore_iterm, 0);
			atomic_set(&ochg.last_iterm_ma, abs(restore_iterm));
			ochg.true_cv_applied = false;
		}
	}

	/* 4. Fast Charge (Mode 1) & Max Turbo (Mode 2) Voter Unlocks */
	if (mode >= OBSIDIAN_CHG_MODE_FAST && batt_temp > OBSIDIAN_CHG_COLD_SLOW_DC) {
		/* Always unlock thermal daemon, PD unverified, regional J6A, and QC3.5/Class-A caps */
		if (chg->fcc_votable) {
			obsidian_unvote_if_enabled(chg->fcc_votable, THERMAL_DAEMON_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, PD_VERIFED_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, J6A_INDIA_FCC_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, J6A_GLOBAL_FCC_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, INDIA_FCC_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, FCC_MAX_QC3P5_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, CLASSA_QC_FCC_VOTER);
			vote(chg->fcc_votable, BATT_PROFILE_VOTER, true, board_fcc_ua);
		}
		if (chg->fv_votable) {
			obsidian_unvote_if_enabled(chg->fv_votable, PD_VERIFED_VOTER);
			obsidian_unvote_if_enabled(chg->fv_votable, J6A_INDIA_FV_VOTER);
		}
		obsidian_unvote_if_enabled(chg->chg_disable_votable, THERMAL_DAEMON_VOTER);
		obsidian_unvote_if_enabled(chg->cp_disable_votable, THERMAL_DAEMON_VOTER);

		/* Unlock ICL across ALL adapter types (PD/PPS, QC2/3/3.5, DCP, FLOAT, Clone) */
		obsidian_apply_icl_for_adapter(chg, mode);

		/*
		 * Mode 2 (Max Turbo): unlock step-chg, six-pin, and mid-range
		 * JEITA throttles during Stage 1 bulk charge only; preserve
		 * stock step/vfloat/JEITA protections once in Stage 2 True-CV.
		 */
		if (mode >= OBSIDIAN_CHG_MODE_TURBO &&
		    stage != OBSIDIAN_STAGE_TRUE_CV &&
		    !aged_cell) {
			obsidian_unvote_if_enabled(chg->fcc_votable, STEP_CHG_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, SIX_PIN_VFLOAT_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, HIGH_VBAT_VOTER);
			obsidian_unvote_if_enabled(chg->fcc_votable, JEITA_VOTER);
			obsidian_unvote_if_enabled(chg->fv_votable, SIX_PIN_VFLOAT_VOTER);
			obsidian_unvote_if_enabled(chg->fv_votable, JEITA_VOTER);
			obsidian_unvote_if_enabled(chg->usb_icl_votable, JEITA_VOTER);
			obsidian_unvote_if_enabled(chg->cp_disable_votable, JEITA_VOTER);
		}

		/*
		 * Engage FFC 4.48V IR-drop compensation during Stage 1 bulk fast charge
		 * on high-power chargers (PD/PPS, QC3, QC3.5) when hardware supports it.
		 */
		if (!aged_cell && chg->support_ffc && stage == OBSIDIAN_STAGE_BULK &&
		    (chg->real_charger_type == POWER_SUPPLY_TYPE_USB_PD ||
		     chg->real_charger_type == POWER_SUPPLY_TYPE_USB_HVDCP_3 ||
		     chg->real_charger_type == POWER_SUPPLY_TYPE_USB_HVDCP_3P5)) {
			if (smblib_get_fastcharge_mode(chg) != 1)
				smblib_set_fastcharge_mode(chg, true);
		}
	} else if (atomic_read(&ochg.usb_fast_charge) &&
		   chg->real_charger_type == POWER_SUPPLY_TYPE_USB &&
		   batt_temp > OBSIDIAN_CHG_COLD_SLOW_DC) {
		obsidian_apply_icl_for_adapter(chg, mode);
	}

	/* 5. Optional User Custom FCC Ceiling (always bounded by board ceiling) */
	if (chg->fcc_votable) {
		if (custom_ma >= OBSIDIAN_MIN_CUSTOM_FCC_MA) {
			int cap_ua = min(custom_ma * 1000, board_fcc_ua);

			vote(chg->fcc_votable, OBSIDIAN_CUSTOM_FCC_VOTER, true, cap_ua);
		} else {
			obsidian_unvote_if_enabled(chg->fcc_votable,
						   OBSIDIAN_CUSTOM_FCC_VOTER);
		}
	}
}

static void obsidian_chg_monitor_fn(struct work_struct *work)
{
	bool keep_running = false;
	unsigned int next_ms = OBSIDIAN_MONITOR_PERIOD_MS;

	mutex_lock(&ochg.lock);
	obsidian_chg_evaluate_locked();
	keep_running = atomic_read(&ochg.usb_present) != 0;
	if (keep_running && ochg.chg)
		smblib_write(ochg.chg, BARK_BITE_WDOG_PET_REG,
			     BARK_BITE_WDOG_PET_BIT);
	if (atomic_read(&ochg.charge_done))
		next_ms = OBSIDIAN_MONITOR_FULL_PERIOD_MS;
	mutex_unlock(&ochg.lock);

	/* Zero idle wakeups: reschedule ONLY while USB charger is connected */
	if (keep_running)
		schedule_delayed_work(&ochg.monitor_work,
				      msecs_to_jiffies(next_ms));
}

void obsidian_chg_notify_usb_present(bool present)
{
	atomic_set(&ochg.usb_present, present ? 1 : 0);
	if (present) {
		mod_delayed_work(system_wq, &ochg.monitor_work,
				 msecs_to_jiffies(250));
	} else {
		mod_delayed_work(system_wq, &ochg.monitor_work, 0);
	}
}
EXPORT_SYMBOL(obsidian_chg_notify_usb_present);

void obsidian_chg_request_reeval(void)
{
	if (!ochg.chg)
		return;
	mod_delayed_work(system_wq, &ochg.monitor_work, msecs_to_jiffies(100));
}
EXPORT_SYMBOL(obsidian_chg_request_reeval);

/* ---------- Sysfs Interface (/sys/kernel/obsidian_chg/) ---------- */

static ssize_t fast_charge_mode_show(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&ochg.mode));
}

static ssize_t fast_charge_mode_store(struct kobject *kobj,
				      struct kobj_attribute *attr,
				      const char *buf, size_t count)
{
	int val, prev;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	if (val < OBSIDIAN_CHG_MODE_STOCK || val > OBSIDIAN_CHG_MODE_TURBO)
		return -EINVAL;

	mutex_lock(&ochg.lock);
	prev = atomic_read(&ochg.mode);
	atomic_set(&ochg.mode, val);
	if (ochg.chg && val == OBSIDIAN_CHG_MODE_STOCK && prev != val) {
		/* Re-trigger stock thermal & power supply evaluation */
		union power_supply_propval pval;
		int cur_lvl = ochg.chg->system_temp_level;

		if (cur_lvl > 0) {
			ochg.chg->system_temp_level = 0;
			pval.intval = cur_lvl;
			smblib_set_prop_system_temp_level(ochg.chg, &pval);
		}
	}
	obsidian_chg_evaluate_locked();
	if (ochg.chg && ochg.chg->batt_psy)
		power_supply_changed(ochg.chg->batt_psy);
	mutex_unlock(&ochg.lock);

	if (atomic_read(&ochg.usb_present))
		mod_delayed_work(system_wq, &ochg.monitor_work,
				 msecs_to_jiffies(OBSIDIAN_MONITOR_PERIOD_MS));

	pr_info("fast_charge_mode set to %d\n", val);
	return count;
}

static ssize_t true_charge_enabled_show(struct kobject *kobj,
					struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&ochg.true_charge));
}

static ssize_t true_charge_enabled_store(struct kobject *kobj,
					 struct kobj_attribute *attr,
					 const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	mutex_lock(&ochg.lock);
	atomic_set(&ochg.true_charge, val ? 1 : 0);
	obsidian_chg_evaluate_locked();
	if (ochg.chg && ochg.chg->batt_psy)
		power_supply_changed(ochg.chg->batt_psy);
	mutex_unlock(&ochg.lock);

	pr_info("true_charge_enabled set to %d\n", val ? 1 : 0);
	return count;
}

static ssize_t usb_fast_charge_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&ochg.usb_fast_charge));
}

static ssize_t usb_fast_charge_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	mutex_lock(&ochg.lock);
	atomic_set(&ochg.usb_fast_charge, val ? 1 : 0);
	obsidian_chg_evaluate_locked();
	mutex_unlock(&ochg.lock);

	pr_info("usb_fast_charge set to %d\n", val ? 1 : 0);
	return count;
}

static ssize_t custom_fcc_ma_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&ochg.custom_fcc_ma));
}

static ssize_t custom_fcc_ma_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	int val, max_ma;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	if (val < 0)
		return -EINVAL;

	mutex_lock(&ochg.lock);
	max_ma = obsidian_get_board_max_fcc_ua(ochg.chg) / 1000;
	if (val > 0)
		val = clamp(val, OBSIDIAN_MIN_CUSTOM_FCC_MA, max_ma);
	atomic_set(&ochg.custom_fcc_ma, val);
	obsidian_chg_evaluate_locked();
	mutex_unlock(&ochg.lock);

	pr_info("custom_fcc_ma set to %d\n", val);
	return count;
}

static ssize_t crit_temp_c_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&ochg.crit_temp_c));
}

static ssize_t crit_temp_c_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	/* Hard clamp strictly inside safe 44..50C window */
	val = clamp(val, OBSIDIAN_CHG_CRIT_TEMP_MIN_C, OBSIDIAN_CHG_CRIT_TEMP_MAX_C);

	mutex_lock(&ochg.lock);
	atomic_set(&ochg.crit_temp_c, val);
	obsidian_chg_evaluate_locked();
	mutex_unlock(&ochg.lock);

	pr_info("crit_temp_c set to %d (soft=%d)\n",
		val, val - OBSIDIAN_CHG_SOFT_OFFSET_C);
	return count;
}

static ssize_t status_show(struct kobject *kobj,
			   struct kobj_attribute *attr, char *buf)
{
	struct smb_charger *chg;
	union power_supply_propval pval = { 0 };
	int eff_fcc_ma = 0, eff_icl_ma = 0, eff_fv_mv = 0;
	int cp_en = 0, vbus_mv = 0, ibus_ma = 0, vbat_mv = 0, ibat_ma = 0;
	int batt_temp_dc = 0, batt_soc = 0, raw_soc, msoc, cc_soc;
	int rbat_mohm = -1, soh_pct = -1, ocv_mv = 0, aged_val = 0;
	int ffc_active = 0, pd_verifed = 0, board_fcc_ma = 0;
	const char *fcc_voter = "NONE", *icl_voter = "NONE";
	const char *fv_voter = "NONE", *cp_voter = "NONE";
	const char *real_type_s = "NONE";
	int crit_c;

	mutex_lock(&ochg.lock);
	chg = ochg.chg;
	crit_c = atomic_read(&ochg.crit_temp_c);
	board_fcc_ma = obsidian_get_board_max_fcc_ua(chg) / 1000;

	if (chg) {
		if (chg->fcc_votable) {
			int r = get_effective_result(chg->fcc_votable);
			const char *c = get_effective_client(chg->fcc_votable);

			eff_fcc_ma = (r > 0) ? (r / 1000) : 0;
			if (c)
				fcc_voter = c;
		}
		if (chg->usb_icl_votable) {
			int r = get_effective_result(chg->usb_icl_votable);
			const char *c = get_effective_client(chg->usb_icl_votable);

			eff_icl_ma = (r > 0) ? (r / 1000) : 0;
			if (c)
				icl_voter = c;
		}
		if (chg->fv_votable) {
			int r = get_effective_result(chg->fv_votable);
			const char *c = get_effective_client(chg->fv_votable);

			eff_fv_mv = (r > 0) ? (r / 1000) : 0;
			if (c)
				fv_voter = c;
		}
		if (!chg->cp_disable_votable)
			chg->cp_disable_votable = find_votable("CP_DISABLE");
		if (chg->cp_disable_votable) {
			int dis = get_effective_result(chg->cp_disable_votable);
			const char *c = get_effective_client(chg->cp_disable_votable);

			cp_en = (atomic_read(&ochg.usb_present) && dis == 0) ? 1 : 0;
			if (c)
				cp_voter = c;
		}
		if (smblib_get_prop_usb_voltage_now(chg, &pval) == 0)
			vbus_mv = pval.intval / 1000;
		if (smblib_get_prop_usb_current_now(chg, &pval) == 0)
			ibus_ma = pval.intval / 1000;
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pval) == 0)
			vbat_mv = pval.intval / 1000;
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_CURRENT_NOW, &pval) == 0)
			ibat_ma = pval.intval / 1000;
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_TEMP, &pval) == 0)
			batt_temp_dc = pval.intval;
		if (smblib_get_prop_from_bms(chg, POWER_SUPPLY_PROP_CAPACITY, &pval) == 0)
			batt_soc = pval.intval;
		aged_val = obsidian_refresh_bms_health_locked(chg, &rbat_mohm,
							      &soh_pct, &ocv_mv) ? 1 : 0;

		ffc_active = smblib_get_fastcharge_mode(chg) == 1 ? 1 : 0;
		pd_verifed = chg->pd_verifed ? 1 : 0;
		real_type_s = obsidian_charger_type_str(chg->real_charger_type);
	}

	raw_soc = atomic_read(&ochg.qg_raw_soc);
	msoc = atomic_read(&ochg.qg_msoc);
	cc_soc = atomic_read(&ochg.qg_cc_soc);
	if (raw_soc < 0)
		raw_soc = batt_soc;
	if (msoc < 0)
		msoc = batt_soc;
	if (cc_soc < 0)
		cc_soc = batt_soc;

	mutex_unlock(&ochg.lock);

	return scnprintf(buf, PAGE_SIZE,
		"mode=%d\n"
		"true_chg=%d\n"
		"usb_fc=%d\n"
		"custom_fcc_ma=%d\n"
		"soft_temp_c=%d\n"
		"crit_temp_c=%d\n"
		"usb_present=%d\n"
		"guard_state=%s\n"
		"stage=%s\n"
		"board_max_fcc_ma=%d\n"
		"eff_fcc_ma=%d\n"
		"fcc_voter=%s\n"
		"eff_icl_ma=%d\n"
		"icl_voter=%s\n"
		"eff_fv_mv=%d\n"
		"fv_voter=%s\n"
		"cp_en=%d\n"
		"cp_voter=%s\n"
		"vbus_mv=%d\n"
		"ibus_ma=%d\n"
		"vbat_mv=%d\n"
		"ibat_ma=%d\n"
		"batt_temp_dc=%d\n"
		"raw_soc=%d\n"
		"msoc=%d\n"
		"cc_soc=%d\n"
		"iterm_ma=%d\n"
		"real_type=%s\n"
		"pd_verifed=%d\n"
		"ffc_active=%d\n"
		"charge_done=%d\n"
		"bms_soh=%d\n"
		"bms_res_uohm=%d\n"
		"ocv_mv=%d\n"
		"aged_cell=%d\n"
		"ov_fcc_ma=%d\n"
		"pd_5v_guard=%d\n"
		"vbus_ov=%d\n"
		"vbus_susp=%d\n",
		atomic_read(&ochg.mode),
		atomic_read(&ochg.true_charge),
		atomic_read(&ochg.usb_fast_charge),
		atomic_read(&ochg.custom_fcc_ma),
		crit_c - OBSIDIAN_CHG_SOFT_OFFSET_C,
		crit_c,
		atomic_read(&ochg.usb_present),
		obsidian_guard_str(atomic_read(&ochg.guard_state)),
		obsidian_stage_str(atomic_read(&ochg.stage)),
		board_fcc_ma,
		eff_fcc_ma,
		fcc_voter,
		eff_icl_ma,
		icl_voter,
		eff_fv_mv,
		fv_voter,
		cp_en,
		cp_voter,
		vbus_mv,
		ibus_ma,
		vbat_mv,
		ibat_ma,
		batt_temp_dc,
		raw_soc,
		msoc,
		cc_soc,
		atomic_read(&ochg.last_iterm_ma),
		real_type_s,
		pd_verifed,
		ffc_active,
		atomic_read(&ochg.charge_done),
		soh_pct,
		(rbat_mohm > 0) ? (rbat_mohm * 1000) : -1,
		ocv_mv,
		aged_val,
		atomic_read(&ochg.ov_fcc_ma),
		obsidian_chg_should_force_5v_pd() ? 1 : 0,
		atomic_read(&ochg.vbus_ov),
		atomic_read(&ochg.vbus_susp));
}

static struct kobj_attribute fast_charge_mode_attr =
	__ATTR(fast_charge_mode, 0664, fast_charge_mode_show, fast_charge_mode_store);
static struct kobj_attribute true_charge_enabled_attr =
	__ATTR(true_charge_enabled, 0664, true_charge_enabled_show, true_charge_enabled_store);
static struct kobj_attribute usb_fast_charge_attr =
	__ATTR(usb_fast_charge, 0664, usb_fast_charge_show, usb_fast_charge_store);
static struct kobj_attribute custom_fcc_ma_attr =
	__ATTR(custom_fcc_ma, 0664, custom_fcc_ma_show, custom_fcc_ma_store);
static struct kobj_attribute crit_temp_c_attr =
	__ATTR(crit_temp_c, 0664, crit_temp_c_show, crit_temp_c_store);
static struct kobj_attribute status_attr =
	__ATTR(status, 0444, status_show, NULL);

static struct attribute *obsidian_chg_attrs[] = {
	&fast_charge_mode_attr.attr,
	&true_charge_enabled_attr.attr,
	&usb_fast_charge_attr.attr,
	&custom_fcc_ma_attr.attr,
	&crit_temp_c_attr.attr,
	&status_attr.attr,
	NULL,
};

static const struct attribute_group obsidian_chg_attr_group = {
	.attrs = obsidian_chg_attrs,
};

/* ---------- Registration & Lifecycle ---------- */

void obsidian_chg_register_smb5(struct smb_charger *chg)
{
	union power_supply_propval pval = { 0 };

	if (!chg)
		return;

	mutex_lock(&ochg.lock);
	ochg.chg = chg;
	ochg.board_max_fcc_ua = (chg->batt_profile_fcc_ua > 0)
		? chg->batt_profile_fcc_ua
		: (board_33w_supported ? 5900000 : 3600000);
	ochg.board_max_fv_uv = (chg->batt_profile_fv_uv > 0)
		? chg->batt_profile_fv_uv : 4480000;

	if (smblib_get_prop_usb_present(chg, &pval) == 0 && pval.intval) {
		atomic_set(&ochg.usb_present, 1);
		mod_delayed_work(system_wq, &ochg.monitor_work,
				 msecs_to_jiffies(1000));
	}
	mutex_unlock(&ochg.lock);

	pr_info("registered SMB5 (board_max_fcc=%dmA, board_max_fv=%dmV, crit=%dC)\n",
		ochg.board_max_fcc_ua / 1000, ochg.board_max_fv_uv / 1000,
		atomic_read(&ochg.crit_temp_c));
}
EXPORT_SYMBOL(obsidian_chg_register_smb5);

void obsidian_chg_unregister_smb5(struct smb_charger *chg)
{
	cancel_delayed_work_sync(&ochg.monitor_work);
	mutex_lock(&ochg.lock);
	if (ochg.chg == chg)
		ochg.chg = NULL;
	atomic_set(&ochg.usb_present, 0);
	mutex_unlock(&ochg.lock);
}
EXPORT_SYMBOL(obsidian_chg_unregister_smb5);

static int __init obsidian_chg_init(void)
{
	int rc;

	mutex_init(&ochg.lock);
	INIT_DELAYED_WORK(&ochg.monitor_work, obsidian_chg_monitor_fn);

	ochg.kobj = kobject_create_and_add("obsidian_chg", kernel_kobj);
	if (!ochg.kobj) {
		pr_err("failed to create /sys/kernel/obsidian_chg\n");
		return -ENOMEM;
	}

	rc = sysfs_create_group(ochg.kobj, &obsidian_chg_attr_group);
	if (rc) {
		pr_err("failed to create sysfs group rc=%d\n", rc);
		kobject_put(ochg.kobj);
		ochg.kobj = NULL;
		return rc;
	}

	pr_info("initialized /sys/kernel/obsidian_chg (true_chg=1, crit=%dC)\n",
		atomic_read(&ochg.crit_temp_c));
	return 0;
}
subsys_initcall(obsidian_chg_init);
