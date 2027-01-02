/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef LPI2C_EVENTS_H
#define LPI2C_EVENTS_H

#include "athrill_device_if.h"

#include "../athrill_i2c_fifo_impl.h"

static const AthrillI2cLayout lpi2c_layout = {
	.depth = LPI2C_DEPTH,
	.minimum_region = LPI2C_MINIMUM_REGION,
	.window = LPI2C_WINDOW,
	.ccr0 = LPI2C_CCR0,
	.ccr1 = LPI2C_CCR1,
	.cfgr0 = LPI2C_CFGR0,
	.cfgr1 = LPI2C_CFGR1,
	.cfgr2 = LPI2C_CFGR2,
	.cfgr3 = LPI2C_CFGR3,
	.cr = LPI2C_CR,
	.der = LPI2C_DER,
	.dmr = LPI2C_DMR,
	.fcr = LPI2C_FCR,
	.fsr = LPI2C_FSR,
	.ier = LPI2C_IER,
	.param = LPI2C_PARAM,
	.rdr = LPI2C_RDR,
	.sr = LPI2C_SR,
	.tdr = LPI2C_TDR,
	.verid = LPI2C_VERID,
	.autostop = LPI2C_AUTOSTOP,
	.bbf = LPI2C_BBF,
	.clkhi = LPI2C_CLKHI,
	.clklo = LPI2C_CLKLO,
	.epf = LPI2C_EPF,
	.fef = LPI2C_FEF,
	.filtscl = LPI2C_FILTSCL,
	.ignack = LPI2C_IGNACK,
	.mbf = LPI2C_MBF,
	.men = LPI2C_MEN,
	.ndf = LPI2C_NDF,
	.prescale = LPI2C_PRESCALE,
	.rdde = LPI2C_RDDE,
	.rdf = LPI2C_RDF,
	.rrf = LPI2C_RRF,
	.rst = LPI2C_RST,
	.rtf = LPI2C_RTF,
	.rxcount = LPI2C_RXCOUNT,
	.rxempty = LPI2C_RXEMPTY,
	.rxwater = LPI2C_RXWATER,
	.sdf = LPI2C_SDF,
	.tdde = LPI2C_TDDE,
	.tdf = LPI2C_TDF,
	.txcount = LPI2C_TXCOUNT,
	.txwater = LPI2C_TXWATER,
	.reset = {
		[LPI2C_VERID / 4U] = LPI2C_VERID_RESET,
		[LPI2C_PARAM / 4U] = LPI2C_PARAM_RESET,
	},
	.keep = {
		[LPI2C_CR / 4U] = LPI2C_CR_KEEP,
		[LPI2C_SR / 4U] = LPI2C_SR_KEEP,
		[LPI2C_IER / 4U] = LPI2C_IER_KEEP,
		[LPI2C_DER / 4U] = LPI2C_DER_KEEP,
		[LPI2C_CFGR0 / 4U] = LPI2C_CFGR0_KEEP,
		[LPI2C_CFGR1 / 4U] = LPI2C_CFGR1_KEEP,
		[LPI2C_CFGR2 / 4U] = LPI2C_CFGR2_KEEP,
		[LPI2C_CFGR3 / 4U] = LPI2C_CFGR3_KEEP,
		[LPI2C_DMR / 4U] = LPI2C_DMR_KEEP,
		[LPI2C_CCR0 / 4U] = LPI2C_CCR0_KEEP,
		[LPI2C_CCR1 / 4U] = LPI2C_CCR1_KEEP,
		[LPI2C_FCR / 4U] = LPI2C_FCR_KEEP,
	},
	.refuse = {
		[LPI2C_CFGR0 / 4U] = LPI2C_CFGR0_REFUSE,
		[LPI2C_CFGR1 / 4U] = LPI2C_CFGR1_REFUSE,
	},
};

#endif
