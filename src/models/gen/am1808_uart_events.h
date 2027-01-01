/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */

static uint32 am1808_uart_event_read(Uart *u, uint32 offset)
{
	Am1808UartValues values;
	uint32 word;

	values.dll_direct_divisor = (u->uart.divisor & 0xFFU);
	values.dlh_direct_divisor = ((u->uart.divisor >> 8U) & 0xFFU);
	am1808_uart_regs_read(&u->regs, &values, offset, &word);
	return word;
}

static std_bool am1808_uart_event_write(Uart *u, const Am1808UartAccess *access, uint32 word)
{
	switch (am1808_uart_regs_write(&u->regs, access, word)) {
	case AM1808_UART_SKIPPED:
		return FALSE;
	case AM1808_UART_DLL_DIRECT:
		uart_16550_write_divisor(&u->uart, 0, (uint8)word); /* V02 */
		break;
	case AM1808_UART_DLH_DIRECT:
		uart_16550_write_divisor(&u->uart, 1, (uint8)word); /* V02 */
		break;
	case AM1808_UART_PWREMU_MGMT:
		uart_16550_enable(&u->uart,
			am1808_uart_receiver_enabled(u->regs.power),
			am1808_uart_transmitter_enabled(u->regs.power)); /* V11, V12, V13, V14, V15 */
		break;
	case AM1808_UART_MDR:
		uart_16550_set_oversampling(&u->uart, am1808_uart_oversampling(word)); /* V16 */
		break;
	default:
		break;
	}
	return TRUE;
}
