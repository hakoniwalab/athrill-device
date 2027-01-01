/* SPDX-License-Identifier: MIT */
/*
 * The shared code of the UART models.
 *
 * What every UART has: a queue for each direction, characters that take time on a line, someone at the other end of
 * the line, and an interrupt. A part adds its registers and says which of the choices below it makes.
 *
 * Rules for all functions
 *   - They know no register, no bit and no name of a part.
 *   - A value that can change with a register is an argument. A value that is fixed for a part is in AthrillUartFixed.
 *   - What happened is in the result. A function does not call the part. One exception: AthrillUartEntries, for what
 *     comes from outside by itself.
 *   - Clocks are those of the CPU since the start. "now" never goes back.
 *   - An argument outside its range is a mistake of the part. It is not checked.
 */
#ifndef ATHRILL_UART_COMMON_H
#define ATHRILL_UART_COMMON_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"

#include <stdio.h>

/* ---- 1. The choices of a part ------------------------------------------------------------------------------- */

typedef enum { ATHRILL_UART_LOSE_NEW, ATHRILL_UART_REPLACE_LAST, ATHRILL_UART_REFUSE } AthrillUartWhenFull;
typedef enum { ATHRILL_UART_FLAG, ATHRILL_UART_NEXT_CHARACTER } AthrillUartLossShownBy;
typedef enum { ATHRILL_UART_APART, ATHRILL_UART_IN_QUEUE } AthrillUartOnTheLine;
typedef enum { ATHRILL_UART_NEVER, ATHRILL_UART_WRITTEN, ATHRILL_UART_BEGINS, ATHRILL_UART_ENDS } AthrillUartMoment;
typedef enum { ATHRILL_UART_NO_FILE, ATHRILL_UART_ONCE, ATHRILL_UART_GROWS } AthrillUartInputFile;
typedef enum { ATHRILL_UART_ON_CHANGE, ATHRILL_UART_AGAIN_WHILE_HIGH } AthrillUartInterrupt;
typedef enum { ATHRILL_UART_AT_ONCE, ATHRILL_UART_IN_TURN } AthrillUartArrives;
typedef enum { ATHRILL_UART_EACH_START, ATHRILL_UART_FIRST_START } AthrillUartTypedSince;
typedef enum { ATHRILL_UART_NO_PARITY, ATHRILL_UART_ODD, ATHRILL_UART_EVEN } AthrillUartParity;
typedef enum { ATHRILL_UART_UNUSED, ATHRILL_UART_OPTIONAL, ATHRILL_UART_REQUIRED } AthrillUartNeed;

/* Constant for a part. The compiler folds it. */
typedef struct {
	uint32 rx_capacity;		/* 1 to 1024 */
	uint32 tx_capacity;		/* 1 to 1024 */
	AthrillUartLossShownBy loss;
	AthrillUartOnTheLine on_the_line;
	AthrillUartMoment console;
	AthrillUartMoment chip;		/* begins, ends or never */
	AthrillUartMoment bus;			/* written, begins or never */
	AthrillUartArrives chip_sends;	/* a chip's characters arrive at once, or each takes its time */
	AthrillUartArrives typed;	/* a debugger's characters arrive at once, or wait until there is room */
	AthrillUartTypedSince typed_since;	/* which start sets the time for typed keys */
	AthrillUartInputFile input_file;
	uint32 file_poll;		/* clocks, 1 or more with grows */
	AthrillUartInterrupt interrupt;
	std_bool dma;
	std_bool flow;
	AthrillUartNeed needs_interrupt;	/* without "required" a missing one is no error */
	AthrillUartNeed needs_clock;		/* the frequency of its own clock. Optional: only a bus or a chip needs it */
	const char *name;		/* for messages and the keys of the settings */
} AthrillUartFixed;

/* ---- 2. Time ------------------------------------------------------------------------------------------------ */

typedef enum { ATHRILL_UART_ROUND_DOWN, ATHRILL_UART_ROUND_UP } AthrillUartRound;

/*
 * The clocks of the CPU in units / (scale * hz) seconds.
 * before  hz > 0, scale > 0.  (units / scale) * rate and scale * rate fit in 64 bits; units * rate need not.
 * result  rounded as asked. 0 for no units.
 */
static inline uint64 athrill_uart_clocks(AthrillClockRate rate, uint64 units, uint32 scale, uint64 hz,
	AthrillUartRound round);

/* now + clocks, or UINT64_MAX if that is too far */
static inline uint64 athrill_uart_after(uint64 now, uint64 clocks);

/* ---- 3. Receiving ------------------------------------------------------------------------------------------- */

/* The part owns the places: characters[fixed->rx_capacity]. All members belong to this code. */
typedef struct {
	uint16 *characters;
	uint32 head;
	uint32 count;
	std_bool lost;		/* a loss that the software has not seen yet */
	std_bool waiting;	/* the timeout runs */
	uint64 timeout_at;	/* kept after the timeout */
} AthrillUartRx;

typedef struct {
	std_bool taken;		/* the character is in the queue now */
	std_bool lost;		/* a character is gone: this one, or the one it replaced */
	std_bool reached;	/* the queue has just come to the level */
} AthrillUartRxPut;

typedef struct {
	uint16 word;		/* 0 if there was none */
	std_bool was_empty;
	std_bool below;		/* the queue is shorter than level_to_clear now */
	std_bool empty;
} AthrillUartRxTake;

/* After it the queue is empty, no loss is kept and no timeout runs. */
static inline void athrill_uart_rx_reset(AthrillUartRx *rx);

/*
 * A character has arrived.
 * before  room <= capacity, level 1 or more
 *         loss_bits: what a character after a loss carries, 0 with ATHRILL_UART_FLAG
 * full    lose_new: the queue stays, lost.  replace_last: the newest one is replaced, taken and lost.
 *         refuse: the queue stays, neither taken nor lost; the sender still has it.  With room 0 nothing is replaced.
 * after   the timeout is as before. The part restarts it with athrill_uart_rx_wait.
 */
static inline AthrillUartRxPut athrill_uart_rx_put(AthrillUartRx *rx, const AthrillUartFixed *fixed, uint16 word,
	uint32 room, uint32 level,
	AthrillUartWhenFull when_full, uint16 loss_bits);

/*
 * The software reads one character, the oldest one.
 * level_to_clear  0 is never
 * after   no timeout runs if the queue is empty.
 */
static inline AthrillUartRxTake athrill_uart_rx_take(AthrillUartRx *rx, const AthrillUartFixed *fixed,
	uint32 level_to_clear);

/* The timeout begins again, if the queue holds something and clocks is not 0. Else it stops. */
static inline void athrill_uart_rx_wait(AthrillUartRx *rx, uint64 now, uint64 clocks);

/* TRUE once, when the timeout is over. The characters stay. */
static inline std_bool athrill_uart_rx_timeout(AthrillUartRx *rx, uint64 now);

/* The queue is empty and no timeout runs. A loss is kept. */
static inline void athrill_uart_rx_clear(AthrillUartRx *rx);

/* Whether there was a loss, which is forgotten now: with ATHRILL_UART_FLAG, when the software reads or clears it. */
static inline std_bool athrill_uart_rx_seen_loss(AthrillUartRx *rx);

/* For a part that tells when nothing has come for a while, also if the software has read everything. */
typedef struct {
	std_bool waiting;
	uint64 quiet_at;	/* kept after it */
} AthrillUartQuiet;

/* A character has ended now. The line is quiet if clocks pass without another one. 0: it does not wait for that. */
static inline void athrill_uart_quiet_wait(AthrillUartQuiet *quiet, uint64 now, uint64 clocks);

/* It does not wait for that any more: the receiver is off. */
static inline void athrill_uart_quiet_stop(AthrillUartQuiet *quiet);

/* TRUE once, when the line has become quiet. */
static inline std_bool athrill_uart_quiet_over(AthrillUartQuiet *quiet, uint64 now);

/* The earlier one of this and another interval, for athrill_uart_next_event. */
static inline uint64 athrill_uart_quiet_next(const AthrillUartQuiet *quiet, uint64 interval, uint64 now);

/* ---- 4. Sending --------------------------------------------------------------------------------------------- */

/* The part owns the places: characters[fixed->tx_capacity]. */
typedef struct {
	uint16 *characters;
	uint32 head;
	uint32 count;		/* with ATHRILL_UART_IN_QUEUE also the one on the line */
	std_bool sending;	/* a character is on the line */
	uint16 on_line;		/* that one. No meaning without sending */
	uint64 ends_at;		/* no meaning without sending */
} AthrillUartTx;

typedef struct {
	std_bool taken;
	std_bool lost;
	std_bool above;		/* the queue is longer than the level now */
} AthrillUartTxPut;

typedef struct {
	uint16 word;
	std_bool empty;		/* nothing waits behind it */
} AthrillUartTxBegin;

typedef struct {
	std_bool ended;		/* FALSE: nothing has ended, the rest has no meaning */
	uint16 word;
	uint64 at;		/* its time, also when the tick is late */
	std_bool at_level;	/* the queue has just come down to the level, or is empty */
	std_bool empty;
} AthrillUartTxEnd;

/* After it nothing waits and nothing is on the line. */
static inline void athrill_uart_tx_reset(AthrillUartTx *tx);

/* The same for the software's own "clear the queue": the next character takes the place it would have had. */
static inline void athrill_uart_tx_clear(AthrillUartTx *tx);

/*
 * The software writes one character.
 * before  room <= capacity, when_full is lose_new or replace_last
 */
static inline AthrillUartTxPut athrill_uart_tx_put(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint16 word,
	uint32 room, uint32 level,
	AthrillUartWhenFull when_full);

/* The line is free and a character waits. Whether the transmitter is on, and CTS, are for the part. */
static inline std_bool athrill_uart_tx_can_begin(const AthrillUartTx *tx);

/*
 * The oldest one goes on the line.
 * before  athrill_uart_tx_can_begin.  clocks 0 is at once, it ends at now
 * after   sending, until athrill_uart_tx_end. Tell the line with athrill_uart_line_show(ATHRILL_UART_BEGINS).
 */
static inline AthrillUartTxBegin athrill_uart_tx_begin(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint64 now,
	uint64 clocks);

/*
 * The character on the line, if its time is over.
 * after   the line is free. Call it until nothing has ended, with athrill_uart_tx_begin(at) between: then a late tick
 *         loses no time.
 */
static inline AthrillUartTxEnd athrill_uart_tx_end(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint64 now,
	uint32 level);

/* The one on the line begins again, after its clock stood still. before: sending */
static inline void athrill_uart_tx_restart(AthrillUartTx *tx, uint64 now, uint64 clocks);

/* What waits is gone. The one on the line goes on, also with ATHRILL_UART_IN_QUEUE. */
static inline void athrill_uart_tx_clear_waiting(AthrillUartTx *tx);

/* The one on the line is gone and nobody gets it. What waits stays. */
static inline void athrill_uart_tx_stop(AthrillUartTx *tx, const AthrillUartFixed *fixed);

/* ---- 5. The other end of the line --------------------------------------------------------------------------- */

typedef struct AthrillUartLine AthrillUartLine;	/* in the code behind this header: no part looks inside */

/* How a character looks on the line. The part tells it when a register changes it, and after a restore. */
typedef struct {
	/* 0: no speed is set. A bus gets and gives nothing, a chip with athrill,peer-line gives nothing.
	 * A character of a bus is lost while its sender has another format, with 3 % for the speed.
	 * The user is told so once until the next reset. */
	uint32 baud;
	uint8 data_bits;	/* 5 to 9 */
	AthrillUartParity parity;
	uint8 stop_half_bits;	/* 1 to 4 */
	std_bool inverted;	/* the receiver's line is inverted. Only a chip with a line of its own looks at it */
	uint64 clocks;		/* the time of a character, for a chip that sends in turn */
} AthrillUartFormat;

/*
 * What comes from outside by itself: a chip, another machine, a debugger. Called from connect on, not before.
 * What comes "in turn" is not given here, but waits for athrill_uart_line_arrived or athrill_uart_line_take.
 */
typedef struct {
	/* FALSE: not taken. Only a sender that can wait looks at it. */
	std_bool (*receive)(void *instance, uint16 word, uint64 now);
	/* the other end is ready. NULL: nobody wants to know */
	void (*cts)(void *instance, std_bool ready);
} AthrillUartEntries;

/* Who this one of the part's UARTs can have at the other end. */
typedef struct {
	/* unused: no console and no input file.  optional: not with a bus. If nobody can type there, it only shows.
	 * required: with a bus it only shows what is sent. */
	AthrillUartNeed console;
	uint32 channel;			/* of the console */
	/* unused: a child in the Devicetree is not looked for.  More than one is an error.
	 * athrill,peer-line = <baud data-bits parity stop-bits inverted> at the UART says how the chip is set. Then what it
	 * sends is lost while the format is another one, with 3 % for the speed. The chip does not notice: it is told
	 * that the character was taken. No speed is another format. A chip without receive_byte only sends. */
	AthrillUartNeed chip;
} AthrillUartPeers;

typedef struct {
	std_bool taken;		/* FALSE: there is nothing, the rest has no meaning */
	uint16 word;
	uint64 at;		/* of a chip: when it ended, also when the tick is late. Typed: now */
} AthrillUartInput;

/* Who was found by connect. The time of a character can depend on it. */
static inline std_bool athrill_uart_line_has_chip(const AthrillUartLine *line);
static inline std_bool athrill_uart_line_has_bus(const AthrillUartLine *line);
static inline std_bool athrill_uart_line_has_console(const AthrillUartLine *line);

/* The last speed given to the chip. */
static inline uint32 athrill_uart_line_baud(const AthrillUartLine *line);

/* The terminal goes to another listener. Drop the held key and its time. Output goes on. */
static inline void athrill_uart_line_leave_terminal(AthrillUartLine *line);

/* It counts for the characters that begin later. */
static inline void athrill_uart_line_format(AthrillUartLine *line, const AthrillUartFormat *format);

/*
 * The receiver goes on or off. The bus is told. No change: nothing.
 * on   keys typed at the terminal before now are never read, and the next typed character can come at once.
 *      With first_start that is so only for the first time since reset. Later the receiver finds the keys that were
 *      typed while it was off, and the next character keeps its time.
 *      A character of the bus that began before now is lost.
 * off  what a chip sends is lost, also what is on its way. One that sends at once is told that it was not taken.
 *      What a debugger sends in turn waits.
 */
static inline void athrill_uart_line_listen(AthrillUartLine *line, std_bool on, uint64 now);

/*
 * A character reaches this moment. Everyone who wants it at this moment gets it: the console, the chip, the bus.
 * before  the part calls it in the order written, begins, ends. It can leave out unused moments.
 * The bus gets just the data bits, with the time now: it puts characters one after the other itself. The console and chip get the byte as given.
 * The last prompt_length bytes of output are kept while the file is open, even while typing.
 * clocks  the time of the character, for the bus or the prompt
 */
static inline void athrill_uart_line_show(AthrillUartLine *line, const AthrillUartFixed *fixed,
	AthrillUartMoment moment, uint16 word, uint64 now, uint64 clocks);

/* The moment "written", which is now. The clock is asked only if somebody needs it. */
static inline void athrill_uart_line_written(AthrillUartLine *line, const AthrillUartFixed *fixed, uint16 word,
	uint64 clocks);

/*
 * The next character of a chip that sends in turn, if its time is over.
 * The line carries one after the other. Each begins when the one before it has ended, and takes the clocks that the
 * format has then. 1024 can wait behind it, then the chip is told that it was not taken.
 * before  the part calls it before it looks at what has arrived, until nothing is taken. It has to find room or a loss.
 */
static inline AthrillUartInput athrill_uart_line_arrived(AthrillUartLine *line, uint64 now);

/* A character of such a chip is on the line now. */
static inline std_bool athrill_uart_line_arriving(const AthrillUartLine *line);

/* The receiver listens and there is somebody who can type. Without, athrill_uart_line_take gives nothing. */
static inline std_bool athrill_uart_line_can_type(const AthrillUartLine *line);

/*
 * The next typed character: what a debugger sent in turn first, then from the input file, then from the terminal.
 * 1024 characters of a debugger can wait, then it is told that one was not taken.
 * With a prompt (DEVICE_CONFIG_<name>_RX_PROMPT, only with "once") a line of the file waits until the console has shown
 * the prompt, and then for the clocks of its last character. While it waits the terminal can type.
 * The prompt is 1 to 64 characters. One that the configuration cannot hold is %XX, two capital hex digits. reset gives
 * -1 if it is written wrong.
 * A prompt counts if its last character comes after the line before it was typed to its end.
 * "once": at its end the file is closed. The end is found when the character after the last one would come. "grows": it is looked at again after file_poll, and the terminal can type.
 * The debugger waits for both times. A file that is typing holds back the terminal. While it waits for a
 * prompt, a key taken before the file time is held until then. With once, only the file sets its own time.
 * before  there is room and the receiver is on. Call until nothing is taken, checking room each time.
 * clocks  how long this character holds back the next one, counted from now. Nothing is lost if a tick is late: what is
 *         typed waits at the host. So a late tick takes one character, and the next one is late too.
 *         The first character of a file can come at once.
 */
static inline AthrillUartInput athrill_uart_line_take(AthrillUartLine *line, const AthrillUartFixed *fixed, uint64 now,
	uint64 clocks);

/* Hold back both the terminal and the file until at least this clock. */
static inline void athrill_uart_line_hold(AthrillUartLine *line, uint64 until);

/* RTS. The chip is told if it changes. rts_level is what it was told last, for a part that turns it off and on at two
 * levels. CTS as it was told last; TRUE if nobody tells it. */
static inline void athrill_uart_line_rts(AthrillUartLine *line, std_bool ready);

/* RTS is off without telling the chip, for a reset of the part: the chip is reset too. */
static inline void athrill_uart_line_rts_reset(AthrillUartLine *line);
static inline std_bool athrill_uart_line_rts_level(const AthrillUartLine *line);
static inline std_bool athrill_uart_line_cts(const AthrillUartLine *line);

/* ---- 6. What the machine is told ---------------------------------------------------------------------------- */

/*
 * The interrupt line: high while there is a cause.
 * causes  one bit for each, 0 is low. Which bit stands for what is up to the part.
 * on_change: the CPU is told when the line changes. One bit for all causes is enough then.
 * again_while_high: for a controller that keeps a request until a handler takes it. It is told of a high line at each
 *   call with a cause that was not there at the last one, or while no handler runs. It is never told of a low line.
 */
static inline void athrill_uart_line_interrupt(AthrillUartLine *line, const AthrillUartFixed *fixed, uint32 causes);

/* A request to the DMA is told if it changes. The DMA may read and write registers of the part before this returns. */
static inline void athrill_uart_line_dma(AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool receive,
	std_bool high);

/*
 * One request to the DMA, up and down at once. Only a part whose node has dmas asks. What the DMA does may ask
 * again before this returns: then the line goes down first, and the next request follows.
 */
static inline void athrill_uart_line_dma_pulse(AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool receive);

/* Ask for a tick: something changed the next event outside a tick. */
static inline void athrill_uart_line_request_tick(AthrillUartLine *line);

/* The next instruction of the CPU has to see what changed. A target without batches needs nothing for it. */
static inline void athrill_uart_line_end_batch(AthrillUartLine *line);

/*
 * The clocks until the part needs its next tick, 1 or more, or ATHRILL_DEVICE_NO_EVENT: with can_send the end
 * of a character, the timeout, the end of a character of a chip that sends in turn and, with can_receive, the next
 * typed character. A file that grows can also have a terminal deadline. The part decides what can_send and
 * can_receive mean. This function does not check whether the receiver is on or has room.
 * With again_while_high it is 1 while there is a cause: nobody says when the handler has ended.
 */
static inline uint64 athrill_uart_next_event(const AthrillUartRx *rx, const AthrillUartTx *tx,
	const AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool can_send, std_bool can_receive, uint64 now);

/* ---- 7. Putting it together --------------------------------------------------------------------------------- */

/*
 * These four do all that the operations of the model have to do for the line, with their messages.
 * create   the operations of the target that are needed are there, and athrill,peer-line is right. -1 if not.
 *          Nothing stays open.
 * connect  finds the interrupt, the clock, and who is at the other end: a bus, a chip or the console.
 *          -1 if something required is missing, or if two exclude each other. With bus never, a bus is not looked for.
 * reset    nothing has come and nothing waits, the input file is read from its start. The interrupt line is low:
 *          with on_change the CPU is told so, also if it was low already.
 *          RTS stays as it was told last. The part sets it before reset so the chip only sees changes.
 *          DEVICE_CONFIG_<name>_RX_FILE names the file. If it cannot be opened: -1 with "once", a warning with "grows".
 *          It does not touch the queues. The receiver is off until the part says that it listens.
 * destroy  the input file is closed. Also after a create that failed. Who is at the other end is not called: a chip is
 *          destroyed before its UART, and the port of the bus may be closed.
 */
static inline sint32 athrill_uart_line_create(AthrillUartLine *line, const AthrillUartFixed *fixed,
	const AthrillDeviceCreateArgs *args);
static inline sint32 athrill_uart_line_connect(AthrillUartLine *line, const AthrillDeviceConnectArgs *args,
	const AthrillUartPeers *peers, const AthrillUartEntries *entries, void *instance);
static inline sint32 athrill_uart_line_reset(AthrillUartLine *line);
static inline void athrill_uart_line_destroy(AthrillUartLine *line);

/* The clock now, the clocks in a second, and the frequency of the UART's own clock: 0 if it is not known */
static inline uint64 athrill_uart_line_now(const AthrillUartLine *line);
static inline AthrillClockRate athrill_uart_line_cpu_rate(const AthrillUartLine *line);
static inline uint64 athrill_uart_line_own_hz(const AthrillUartLine *line);

#include "athrill_uart_common_impl.h"

#endif
