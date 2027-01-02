/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef LPSPI_EVENTS_H
#define LPSPI_EVENTS_H

#include "athrill_device_if.h"

#include "../athrill_spi_fifo_impl.h"

static const AthrillSpiLayout lpspi_layout = {
	.depth = LPSPI_DEPTH,
	.minimum_region = LPSPI_MINIMUM_REGION,
	.window = LPSPI_WINDOW,
	.ccr = LPSPI_CCR,
	.cfgr0 = LPSPI_CFGR0,
	.cfgr1 = LPSPI_CFGR1,
	.cr = LPSPI_CR,
	.der = LPSPI_DER,
	.dmr0 = LPSPI_DMR0,
	.dmr1 = LPSPI_DMR1,
	.fcr = LPSPI_FCR,
	.fsr = LPSPI_FSR,
	.ier = LPSPI_IER,
	.param = LPSPI_PARAM,
	.rdr = LPSPI_RDR,
	.rsr = LPSPI_RSR,
	.sr = LPSPI_SR,
	.tcr = LPSPI_TCR,
	.tdr = LPSPI_TDR,
	.verid = LPSPI_VERID,
	.fcf = LPSPI_FCF,
	.framesz = LPSPI_FRAMESZ,
	.master = LPSPI_MASTER,
	.mbf = LPSPI_MBF,
	.men = LPSPI_MEN,
	.rdde = LPSPI_RDDE,
	.rdf = LPSPI_RDF,
	.rrf = LPSPI_RRF,
	.rst = LPSPI_RST,
	.rtf = LPSPI_RTF,
	.rxcount = LPSPI_RXCOUNT,
	.rxempty = LPSPI_RXEMPTY,
	.rxwater = LPSPI_RXWATER,
	.sof = LPSPI_SOF,
	.tcf = LPSPI_TCF,
	.tdde = LPSPI_TDDE,
	.tdf = LPSPI_TDF,
	.txcount = LPSPI_TXCOUNT,
	.txwater = LPSPI_TXWATER,
	.wcf = LPSPI_WCF,
	.reset = {
		[LPSPI_VERID / 4U] = LPSPI_VERID_RESET,
		[LPSPI_PARAM / 4U] = LPSPI_PARAM_RESET,
		[LPSPI_TCR / 4U] = LPSPI_TCR_RESET,
	},
	.keep = {
		[LPSPI_CR / 4U] = LPSPI_CR_KEEP,
		[LPSPI_SR / 4U] = LPSPI_SR_KEEP,
		[LPSPI_IER / 4U] = LPSPI_IER_KEEP,
		[LPSPI_DER / 4U] = LPSPI_DER_KEEP,
		[LPSPI_CFGR0 / 4U] = LPSPI_CFGR0_KEEP,
		[LPSPI_CFGR1 / 4U] = LPSPI_CFGR1_KEEP,
		[LPSPI_DMR0 / 4U] = LPSPI_DMR0_KEEP,
		[LPSPI_DMR1 / 4U] = LPSPI_DMR1_KEEP,
		[LPSPI_CCR / 4U] = LPSPI_CCR_KEEP,
		[LPSPI_FCR / 4U] = LPSPI_FCR_KEEP,
		[LPSPI_TCR / 4U] = LPSPI_TCR_KEEP,
	},
	.refuse = {
		[LPSPI_CFGR0 / 4U] = LPSPI_CFGR0_REFUSE,
		[LPSPI_CFGR1 / 4U] = LPSPI_CFGR1_REFUSE,
		[LPSPI_TCR / 4U] = LPSPI_TCR_REFUSE,
	},
};

#endif
