# Saving and restoring a device model

Status: works for the EV3 board (`lego-ev3`), Pixhawk 4, Pixhawk 6C, and the Raspberry Pi Zero 2 W without USB,
Bluetooth, Wi-Fi and virtio. A board with a model that cannot be saved yet is refused, with the name of the part. **The
form of the saved files may still change**, and a file of an older form is refused. Issue: hakoniwalab/athrill-device#271.

| To know | Read |
|---|---|
| how to save and restore a run, the files, the moment | `docs/snapshot.md` of toppers/athrill |
| what is saved of one part, and why | [State specifications](state/README.md), with a table of all parts |
| how a model gets the functions for it | this page |

All machines wait at a boundary. No callback, register access, DMA transfer loop or tick is under way.
Then each model goes through its values once, with one function for asking, saving, checking and loading.

## A model

```c
static void timer_fields(void *instance, const AthrillStateIo *io)
{
	Timer *t = instance;

	ATHRILL_STATE_U32(io, t, control, UINT32_MAX);
	ATHRILL_STATE_U64(io, t, last);
	ATHRILL_STATE_BOOL(io, t, irq_level);
	uint32 head = ATHRILL_STATE_U32(io, t, head, FIFO_SIZE - 1U);
	uint32 count = ATHRILL_STATE_U32(io, t, count, FIFO_SIZE);
	for (uint32 i = 0; i < count; i++) {
		ATHRILL_STATE_U8(io, t, fifo[(head + i) % FIFO_SIZE], UINT8_MAX);
	}
}

static const AthrillDeviceStateOps timer_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "vendor,timer", 1, NULL, timer_fields, NULL, NULL
};
```

Each macro names the member once. It gives the member's address, its name and its largest valid value to `io`, and
returns the value: that of the model on asking and saving, that of the file on checking and loading. On checking, the
member itself stays as it is. So a function uses the returned value, never the member, to decide what comes next, as with
`head` and `count` here.

A value over its limit is refused, and 0 is returned. The function then ends normally, whatever the file has.

## The interface

```c
/* include/athrill_state.h */
#define ATHRILL_STATE_ABI 2U

typedef enum {
	ATHRILL_STATE_TYPE_U8, ATHRILL_STATE_TYPE_U16, ATHRILL_STATE_TYPE_U32, ATHRILL_STATE_TYPE_U64,
	ATHRILL_STATE_TYPE_S32, ATHRILL_STATE_TYPE_S64, ATHRILL_STATE_TYPE_F32, ATHRILL_STATE_TYPE_F64,
	ATHRILL_STATE_TYPE_BOOL		/* an int or std_bool in memory, one byte in the file */
} AthrillStateType;

typedef struct {
	uint32_t abi;
	uint32_t struct_size;
	AthrillStateMode mode;
	void *context;
	/* field NULL: there is no place for it now, as on checking a list that does not exist yet.
	 * Returns the integer's bits, or 0 for a floating-point number. */
	uint64_t (*value)(void *context, const char *name, AthrillStateType type, void *field, uint64_t most);
	void (*bytes)(void *context, const char *name, void *data, uint64_t size);
	/* The part cannot be saved, or the values do not fit. May be called several times. */
	void (*refuse)(void *context, const char *reason);
	/* Something of the host is connected. need: what has to be there on restore. */
	void (*outside)(void *context, const char *kind, const char *need);
	/* The read-only image that the changes refer to. Give the same setting in every mode. */
	void (*disk)(void *context, const char *setting, const char *path);
	/* This part compares the device setting itself. Call it in every mode, also without a value. */
	void (*own_setting)(void *context, const char *setting);
} AthrillStateIo;

/* include/athrill_device_if.h, ABI 1.36 */
typedef struct AthrillDeviceStateOps {
	uint32 abi;
	uint32 struct_size;
	const char *type;
	uint32 version;		/* 0: the model has no state. fields is NULL then */
	/* On asking only, before fields. NULL: it can always be saved. It may finish work that a thread of its own
	 * has begun, but uses no result of it. */
	void (*ask)(void *instance, const AthrillStateIo *io);
	void (*fields)(void *instance, const AthrillStateIo *io);
	/* All parts have their values. Makes what follows from the model's own, and opens its outputs. Calls no
	 * other model. */
	void (*loaded)(void *instance);
	/* For a model that has more than itself, as a world or noise: gives further parts. */
	void (*parts)(void *instance, const AthrillStateParts *parts);
} AthrillDeviceStateOps;

/* AthrillDeviceModelOps, after values; NULL or a smaller struct_size: not supported */
	const AthrillDeviceStateOps *state;

/* AthrillDeviceTargetOps, after stable_read: the machine is being restored */
	std_bool (*restoring)(void *target);
	/* Private directory for changes to disks, or NULL without snapshots. */
	const char *(*changes_directory)(void *target);

/* For the target */
void athrill_device_state(AthrillDeviceRuntime *runtime, const AthrillStateParts *parts);
```

Plugins built for ABI 1.35 or before work as they did. With one, a save is refused with the node's path and the model's
name. "Has no state" is version 0, and is something else than a missing `state`.

## Rules for a model

1. **Values only.** No pointer, handle, function or index of the host. A pointer into an array of the model is saved as
   an index. Connections are made by the normal start.
2. **As it is now.** Do not tick, settle, drain or read a register to save. A lazy clock is saved with the clock it
   stands at, and so are a deadline and a remainder.
3. **What it saw last.** The last level of an input, the last level it drove, a request already made, a warning already
   given. The other end saves its own.
4. **No effect on loading.** Assign members. Do not call the model's own register, line, select or transfer functions.
   `loaded` neither: it works out tables and views, and it does not send or drive. It can ask for a tick, if the new run
   can have something to do that the saved one did not know of: a viewer, or later entries of a list.
5. **Held results are values.** A reply read before its register changed, a held vector and a drawn frame are saved even
   if they look like they could be computed again.
6. **Things that exist only sometimes.** Save first whether they do. On loading, make them with the helper's
   `..._restore` function, which calls nobody, then load them.
7. **Quiet start.** While `restoring()` is true, `create`, `connect` and `reset` do not open a file, port, device or
   thread that writes or sends, and do not begin physics. `loaded` does.
8. **Version.** It goes up with any change of what `fields` does. An older file is refused.

The order of parts has no meaning, as no part looks at another before `loaded`.

## What the runtime saves

The part `board` has what belongs to no model: the level of each GPIO line, the last level that each watcher was told,
until when the line of a bus port is busy, and, with skipping of ticks, until when each part promised to have nothing to
do ([its specification](state/runtime.md)).

The bus module saves for each port its requests, notices and events in their order, the counters, the state and the
time at which the line is free, and for Ethernet the addresses learned. The numbers of requests go on
([its specification](state/device-bus.md)). All machines on the buses are in the same snapshot, so a bus has nothing
outside.

Shared helpers have functions of their own that a model calls from its `fields`: the channel and the SPI, I2C, UART, SD
and DMA protocols, the 16550, SPI bus, SD card, IMU filter and scenario.

Before saving, the EV3 body calls `hako_step_worker_settle` and saves the results of the steps it has yet to use.

```c
/* channel, protocols: as created, but without telling anybody */
/* hako_step_worker.h */
/* Waits until all steps begun have ended. Their results stay. */
void hako_step_worker_settle(HakoStepWorker *worker);
```

On restore the body puts the results into its own steps. For each step, oldest first, it starts a function
that returns 0 at once. The usual wait then takes the next saved result.

## Disks

A model checks the target's minor version (at least 36), struct size and callback before calling
`changes_directory`. A NULL directory means ordinary reads and writes on the image. With a directory,
the SD card opens the image read-only. **The run never writes the image. Keep it unchanged for restore.**

`disk_changes_open` makes a sparse file named after the setting in the machine's private directory.
The first write copies the 4096-byte unit from the image and marks it. Later accesses to that unit use
the file. A reset keeps both the file and the marks. The target removes the directory at the end.

After the card's small values, `disk_changes_state` calls `io->disk` with the setting and image path.
The host checks the file on asking. On saving it writes the image size as a u64 and the 64 characters
of its SHA-256 into this part. On checking it compares both with the image. On loading it reads past them.
The model then saves the count of marked units and each unit's number and 4096 bytes in ascending order.
Checking validates the count and numbers. Loading writes the units to the
new file and marks them. A later save includes writes from before and after the restore.

## Lists of inputs

The host compares every device setting, and refuses a restore with another value. A part takes a setting over with
`io->own_setting`, and then compares what it has to. The host refuses a restore if only one of the two sides did so.

`input_list_state` does this for a list `ms:...,ms:...` of inputs. It saves the part's time and a hash of the entries up to
it. On a restore these entries have to be the same, and later ones can differ. An entry put in before the saved time
would be made too late, so it is refused. After loading, a part whose list can have more entries than before asks for a
tick, as the promise of when it has something to do is older than the list.

An input file is alike: the STM32's console UART saves how far it has read `DEVICE_CONFIG_STM32_UART_RX_FILE` and a hash of
that part. On a restore the file has to begin with it. What follows is free, and is read from the restore on. The PL011 does
the same with `DEVICE_CONFIG_PL011_RX_FILE`. The functions for it are in `src/models/input_file.h`.

## Forgotten members

A forgotten member is the likely mistake, and a run can look right for long with one.
`tools/state_fields.py` therefore reads the structs from the compiler (`clang -Xclang -ast-dump=json`) and the names from
the `ATHRILL_STATE_...` macros. Each member of a model's structs has to be either in the function or in
`docs/spec/state-not-saved.txt` with a reason:

```text
# file             member               reason
stm32_uart.c       Uart.irq             link       made by connect
stm32_uart.c       Uart.clock_hz        set up     from the device tree, not changed later
stm32_uart.c       Uart.frame_clocks    derived    by loaded, from baud and format
stm32_uart.c       Uart.sink_file       outside    begins anew
```

A member that is in neither place, or no longer exists, fails the test. So does a change of the saved members without
a change of the version: `docs/spec/state-versions.txt` has the names for each type and version.
The tool finds a missing member. That a member is called derived although it is not is found by the run tests below only.

## Tests of a model

Each model gets one more test on top of its present one, with the same scenario:

```text
at every step k of the scenario
  save model A  ->  a new instance B, restoring  ->  check, load, loaded  ->  save B: the same bytes
  go on with both to the end: the same register values, interrupts with their clocks, bytes and next ticks
```

During loading, a test target counts each call to it. There must be none.

These moments have to be among the steps, where the model exists on the board:

- an interrupt line that is still high after the controller's latch was cleared, and a held interrupt number
- a timer between its match and the reload, and a watchdog halfway through its key
- a UART with a byte in the shifter, one waiting and one received, and with its receive timeout running
- the two bytes of one SPI reply, and a display command with half of its parameters
- a DMA request made while the channel was off, and a completion not yet acknowledged
- a PWM or capture unit with a new value waiting for the period's end
- a processor inside a device asleep with its wake-up armed
- an SD card between the block and its answer, and with its clock stopped
- a serial sensor in the middle of a message, its check sum still to come, and before a repeat
- physics steps computed but not yet used

The whole-machine tests are in toppers/athrill.

## Boards

The first is done. Of the second, `pixhawk4` and `pixhawk6c` can be saved. The third is the plan.

| Order | Board | Adds |
|---|---|---|
| 1 | AM1808 with an ARM926, `lego-ev3` | the runtime, channels, 16550, SPI, DMA, SD card, PWM, PRU, step worker |
| 2 | STM32, `pixhawk4` and the others | timers, DMA streams made at run time, sensors' FIFOs and filters, CAN, DShot, FRAM |
| 3 | BCM2711 with Linux | large memory and disks, USB, Wi-Fi and Bluetooth, several cores |

A board is done when no model on it is missing, the tool has nothing to report and the tests pass with tick skipping on
and off. Models with physics are part of a board only once their library has the functions.
