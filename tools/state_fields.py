#!/usr/bin/env python3
"""Check snapshot fields against C or C++ declarations and the saved versions."""
# SPDX-License-Identifier: MIT

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
# The buses between machines are a module of their own, in C++: each function and the records whose members it saves.
BUS = "device_bus.cpp"
BUS_ROOTS = {
    "athrill_device_bus_state": ("AthrillDeviceBus",),
    "bus_fields": ("Bus",),
    "port_fields": ("AthrillDeviceBusPort",),
    "address_fields": ("Address",),
    "request_fields": ("Request",),
    "notice_fields": ("Notice",),
    "event_fields": ("Event",),
    "frame_fields": ("AthrillDeviceBusFrame",),
}
DEVICE_ROOTS = {"athrill_device.c": ("athrill_device_state", "runtime_fields")}
DEVICE_HELPERS = {
    "disk_changes_state": ("models/disk_changes.c", ()),
    "input_list_state": ("models/input_list.c", ()),
    "uart_16550_state": ("models/uart_16550.c", ("Uart16550", "AthrillUartLineState")),
    "uart_16550_state_fields": ("models/uart_16550.c", ("Uart16550",)),
    "athrill_channel_state": ("channel.c", ("AthrillChannel", "ChannelFifo")),
    "athrill_uart_protocol_state": ("protocol_uart.c", ("AthrillUartProtocol",)),
    "spi_bus_state": ("models/spi_bus.c", ("SpiBus", "SpiBusChip")),
    "athrill_spi_protocol_state": ("protocol_spi.c", ("AthrillSpiProtocol",)),
    "virtio_mmio_state": ("models/virtio_mmio.c", ("VirtioMmio",)),
    "virtio_queue_state": ("models/virtio_mmio.c", ("VirtioQueue",)),
    "ethernet_phy_state": ("models/ethernet_phy.c", ("EthernetPhy",)),
    "usb_acm_fields": ("models/usb_acm.c", ("UsbAcm",)),
    "usb_input_state": ("models/usb_input.c", ("UsbInput",)),
    "xhci_fields": ("models/xhci.c", ("Xhci",)),
    "xhci_port_fields": ("models/xhci.c", ("Xhci",)),
    "xhci_slot_fields": ("models/xhci.c", ("Xhci",)),
    "usb_hid_state": ("models/usb_input.c", ("Hid",)),
    "brcm_backplane_state": ("models/brcm_backplane.c", ("BrcmBackplane", "BrcmBoot")),
    "brcm_boot_state": ("models/brcm_backplane.c", ("BrcmBackplane",)),
    "brcm_scan_state": ("models/brcm_fmac.c", ("BrcmFmac",)),
    "brcm_connection_state": ("models/brcm_fmac.c", ("BrcmFmac",)),
    "h4_state": ("models/h4.c", ("H4",)),
    "bcm_patch_state": ("models/bcm_bt_patch.c", ("BcmPatch",)),
    "hci_state": ("models/hci.c", ("Hci",)),
    "le_link_state": ("models/le_link.c", ("LeLink",)),
    "le_advertiser_state": ("models/le_link.c", ("LeLink",)),
    "le_scanner_state": ("models/le_link.c", ("LeLink", "LeSeen")),
    "le_initiator_state": ("models/le_link.c", ("LeLink",)),
    "le_connection_state": ("models/le_connection.c", ("LeConnection",)),
    "le_queue_state": ("models/le_connection.c", ("LeConnection", "LePacket")),
    "le_exchange_state": ("models/le_connection.c", ("LeExchange",)),
    "sdpcm_state": ("models/sdpcm.c", ("Sdpcm", "SdpcmFrame")),
    "brcm_fmac_state": ("models/brcm_fmac.c", ("BrcmFmac", "BrcmScan", "BrcmEvent")),
    "wifi_ap_state": ("models/wifi_ap.c", ("WifiAp", "WifiFrame")),
    "echo_host_state": ("models/echo_host.c", ("EchoHost", "EchoConnection")),
    "screen_input_state": ("models/screen_input.c", ("ScreenInputQueue", "ScreenInputEvent")),
}
# These embedded objects are checked under their own types when their
# state functions are reached, as opposed to a second copy under the model.
DELEGATED = {
    "Uart.regs": "Am1808UartRegs",
    "Uart.uart": "Uart16550", "Uart16550.regs": "Uart16550Regs",
    "Uart16550.line": "UartLine",
    "UartLine.flow": "UartFlow",
    "Pl011.regs": "Pl011Regs",
    "Pl011.rx": "UartReceive",
    "Pl011.tx": "UartTransmit",
    "Pl011.line": "UartLine",
    "UartLine.terminal": "UartTerminal",
    "Lpuart.regs": "LpuartRegs",
    "ImxQtimer.regs": "ImxQtimerRegs", "ImxQtimer.timer": "AthrillTimerReload",
    "AthrillTimerReload.counters": "AthrillReloadCounter",
    "ImxGpt.regs": "ImxGptRegs", "ImxGpt.timer": "AthrillTimer",
    "ImxGpio.regs": "ImxGpioRegs", "ImxGpio.bank": "AthrillGpioBank",
    "UartLine.typing": "UartTyping",
    "UartLine.bus": "UartBus",
    "Timg.timer": "Timer", "Esp32s3Sha.sha": "Sha",
    "Spi.bus": "SpiBus", "Lcd.input": "ScreenInputQueue",
    "VirtioBlock.mmio": "VirtioMmio", "VirtioBlock.queue": "VirtioQueue",
    "VirtioNet.mmio": "VirtioMmio", "VirtioNet.queues": "VirtioQueue",
    "UsbInput.hid": "Hid",
    "SdioCard.chip": "BrcmBackplane", "SdioCard.port": "Sdpcm", "SdioCard.fmac": "BrcmFmac",
    "Chip.radio.h4": "H4", "Chip.patch": "BcmPatch", "Chip.radio.hci": "Hci",
    "Vhci.radio.h4": "H4", "Vhci.radio.hci": "Hci", "Hci.le": "LeLink", "LeLink.connection": "LeConnection",
    "LeConnection.version": "LeExchange", "LeConnection.features": "LeExchange",
    "Esp32Wifi.ap": "WifiAp", "WifiAp.host": "EchoHost",
    "Body.motors": "Ev3Motor", "Body.runtime": "Ev3Runtime",
    "ParallelStep.sample": "AthrillDeviceEv3Sample",
}

# These pointers own tables. Other pointers are links, not embedded state.
TABLES = {
    "AthrillDeviceRuntime.nodes", "AthrillDeviceRuntime.gpio_lines",
    "AthrillDeviceRuntime.gpio_watches", "AthrillDeviceRuntime.gpio_subscribers",
    "AthrillDeviceRuntime.plugins", "AthrillDeviceRuntime.bus_ports.ports",
    "HakoSensorModel.ahead",
    "AthrillDeviceRuntime.nodes[].dma_tuples", "Script.events",
}


def walk(node):
    yield node
    for child in node.get("inner", []):
        yield from walk(child)


def first(node, kind):
    return next((n for n in walk(node) if n.get("kind") == kind), None)


def reference(node):
    ref = first(node, "DeclRefExpr")
    return ref["referencedDecl"]["name"] if ref else None


def base_type(node):
    name = node["type"]["qualType"].split("[", 1)[0].strip()
    return re.sub(r"^(?:const )?(?:struct |union )?(?:\(anonymous namespace\)::)?", "", name.rstrip(" *&"))


def records(tree):
    """Include declarations from headers. A typedef can name an anonymous record."""
    definitions = {n["id"]: n for n in walk(tree)
                   if n.get("kind") in ("RecordDecl", "CXXRecordDecl") and n.get("completeDefinition")}
    by_name = {n["name"]: n for n in definitions.values() if n.get("name")}
    for node in walk(tree):
        if node.get("kind") != "TypedefDecl":
            continue
        record = first(node, "RecordType")
        if record:
            decl = record["decl"]
            definition = definitions.get(decl["id"], by_name.get(decl.get("name")))
            if definition:
                by_name[node["name"]] = definition
    return by_name


def members(record, prefix, types, delegated=()):
    """Expand embedded records, including anonymous structs and unions."""
    nested = None
    for field in record.get("inner", []):
        if field["kind"] in ("RecordDecl", "CXXRecordDecl"):
            nested = field
        if field["kind"] != "FieldDecl":
            continue
        name = field.get("name", "")
        path = prefix + "." + name if name else prefix
        spelling = field["type"]["qualType"]
        pointer = "*" in spelling
        # A mutex is a host object. Its members differ between platforms.
        child = None if base_type(field) == "pthread_mutex_t" else types.get(base_type(field))
        if not pointer and DELEGATED.get(path) == base_type(field) and base_type(field) in delegated:
            continue
        if not child and ("anonymous" in spelling or "unnamed" in spelling):
            child = nested
        if child and (not pointer or path in TABLES):
            if "[" in spelling or pointer:
                path += "[]"
            yield from members(child, path, types, delegated)
        else:
            yield path


def own_members(record):
    """The names in a record, with those of anonymous structs and unions in it."""
    nested = None
    for field in record["inner"]:
        if field["kind"] in ("RecordDecl", "CXXRecordDecl"):
            nested = field
        elif field["kind"] == "FieldDecl":
            if field.get("name"):
                yield field["name"]
            else:
                yield from own_members(nested)


def member_path(node):
    """The path from a pointer argument to a nested record or table entry."""
    if node["kind"] == "MemberExpr":
        return member_path(node["inner"][0]) + "." + node["name"]
    if node["kind"] == "ArraySubscriptExpr":
        return member_path(node["inner"][0]) + "[]"
    if node["kind"] == "ConditionalOperator":
        return member_path(node["inner"][-1])
    return member_path(node["inner"][0]) if node.get("inner") else ""


def saved_fields(function, functions, visited, called=None, prefix=None):
    """The macros expand to io->value or io->bytes with the stringified member."""
    if function in visited:
        return
    visited.add(function)
    explicit = called is not None
    if explicit:
        called.add(function)
    for call in walk(functions[function]):
        if call.get("kind") not in ("CallExpr", "CXXMemberCallExpr"):
            continue
        callee, *args = call["inner"]
        member = first(callee, "MemberExpr")
        if explicit and call["kind"] == "CXXMemberCallExpr":
            helper = base_type(member["inner"][0]) + "::" + member["name"]
            if helper in functions:
                yield from saved_fields(helper, functions, visited, called)
            continue
        boolean = not member and reference(callee) == "state_bool"
        if not member and not boolean:
            helper = reference(callee)
            if helper in functions:
                path = prefix
                if prefix and len(args) > 1:
                    # Follow a shared fields function into the member it visits.
                    path += member_path(args[1])
                yield from saved_fields(helper, functions, visited, called, path)
            continue
        if explicit and member and member["name"] == "begin":
            kind = json.loads(first(args[1], "StringLiteral")["value"])
            part = json.loads(first(args[3], "StringLiteral")["value"])
            version = int(first(args[4], "IntegerLiteral")["value"])
            yield (kind + "/" + part, version)
            continue
        if not boolean and member.get("name") not in ("value", "bytes"):
            continue
        field = args[2 if boolean or member["name"] == "bytes" else 3]
        label = first(args[1], "StringLiteral")
        if not label:
            continue
        name = json.loads(label["value"])
        if "expansionLoc" not in label["range"]["begin"] and (
                explicit or prefix or function in ("disk_changes_state", "input_list_state", "pending_fields",
                                                   "hako_sensor_link_fields")):
            yield "@" + name
            continue
        if not first(field, "MemberExpr"):
            continue
        obj = first(field, "DeclRefExpr")
        if explicit:
            # The object may itself be a member, as in &cpu.cores[i].
            obj = first(field, "MemberExpr")["inner"][0]
            for _ in range(name.count(".")):
                obj = first(obj, "MemberExpr")["inner"][0]
        if obj:
            name = re.sub(r"\[[^]]*\]", "[]", name).replace(" ", "")
            yield (prefix or base_type(obj)) + "." + re.sub(r"(?:\[\])+$", "", name)
    if explicit or prefix or function == "ev3_sample_fields":
        # Count each call in the version. The EV3 saves samples both in
        # its history and in steps already made.
        visited.remove(function)


def initializers(tree, type_name):
    for node in tree["inner"]:
        if node.get("kind") == "VarDecl" and base_type(node) == type_name:
            init = first(node, "InitListExpr")
            if init:
                yield node["name"], init["inner"]


def instance_type(function, types):
    # Follow creation to find the instance even when all saved fields are
    # delegated to embedded records, or the model has no fields function.
    result = [n for n in function["inner"] if n["kind"] == "ParmVarDecl"][-1]["name"]
    for node in walk(function):
        # A shared allocator receives the instance pointer and sizeof(Record)
        # directly, and returns the status of creation to the caller.
        if node.get("kind") == "ReturnStmt":
            call = first(node, "CallExpr")
            if call:
                args = call["inner"][1:]
                if any(reference(arg) == result for arg in args):
                    for arg in args:
                        if arg.get("kind") == "UnaryExprOrTypeTraitExpr" and arg.get("name") == "sizeof":
                            name = arg.get("argType", {}).get("qualType")
                            if name in types:
                                return name
        if node.get("kind") == "BinaryOperator" and node.get("opcode") == "=":
            left, right = node["inner"]
            if left.get("opcode") == "*" and reference(left) == result:
                obj = first(right, "DeclRefExpr")
                if obj and base_type(obj) in types:
                    return base_type(obj)
    return None


def schemas(tree, source, clang, flags):
    filename = source.name
    types = records(tree)
    functions = {n["name"]: n for n in tree["inner"] if n.get("kind") == "FunctionDecl"
                 and any(c.get("kind") == "CompoundStmt" for c in n.get("inner", []))}
    # The model calls these helpers in other translation units. The opaque
    # records and the macros that describe them live with their definitions.
    helpers = DEVICE_HELPERS
    directory = ROOT / "src"
    if filename == "ev3_body.c":
        directory = source.parent
        link = ROOT / "board/robot-runtime/src/hako_sensor_device_link_robot_runtime.c"
        helpers = {
            "ev3_motor_fields": ("ev3_motors.c", ()),
            "ev3_runtime_fields": ("ev3_runtime.c", ()),
            "ev3_sample_fields": ("ev3_runtime.c", ()),
            "hako_sensor_link_fields": (link, ("RobotLink",)),
            "input_list_state": (ROOT / "src/models/input_list.c", ()),
        }
    calls = {reference(n) for n in walk(tree) if n.get("kind") == "CallExpr"}
    trees = {}
    while calls & helpers.keys() - functions.keys():
        name = min(calls & helpers.keys() - functions.keys())
        path, names = helpers[name]
        if path not in trees:
            trees[path] = syntax_tree(clang, directory / path, flags, {})
        helper = trees[path]
        definitions = records(helper)
        types.update({record: definitions[record] for record in names})
        functions[name] = next(n for n in helper["inner"] if n.get("name") == name
                               and n.get("kind") == "FunctionDecl" and first(n, "CompoundStmt"))
        calls.update(reference(n) for n in walk(functions[name]) if n.get("kind") == "CallExpr")
    columns = [f["name"] for f in types["AthrillDeviceModelOps"]["inner"] if f["kind"] == "FieldDecl"]
    creates = {reference(init[columns.index("state")]): reference(init[columns.index("create")])
               for _, init in initializers(tree, "AthrillDeviceModelOps") if len(init) == len(columns)}
    for name, init in initializers(tree, "AthrillDeviceStateOps"):
        kind = json.loads(first(init[2], "StringLiteral")["value"])
        version = int(first(init[3], "IntegerLiteral")["value"])
        fields = reference(init[5]) if len(init) > 5 else None
        if (version == 0) != (fields is None):
            raise ValueError(f"{filename}: {kind} has the wrong fields function for version {version}")
        yield kind, version, fields, creates.get(name), types, functions
    if filename in DEVICE_ROOTS:
        entry, fields = DEVICE_ROOTS[filename]
        for call in walk(functions[entry]):
            if call.get("kind") != "CallExpr":
                continue
            args = call["inner"]
            member = first(args[0], "MemberExpr")
            if member and member["name"] == "begin":
                kind = json.loads(first(args[4], "StringLiteral")["value"])
                version = int(first(args[5], "IntegerLiteral")["value"])
                yield kind, version, fields, None, types, functions


def read_spec(path, count):
    entries = {}
    key = None
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        words = line.partition("#")[0].split()
        if not words:
            continue
        if count == 2 and line.startswith("\t") and key:
            entries[key].extend(words)
            continue
        key = tuple(words[:2])
        if len(words) < count or key in entries:
            raise ValueError(f"{path}:{number}: missing or duplicate entry")
        entries[key] = words[2:]
    return entries


def syntax_tree(clang, source, flags, roots):
    cpp = source.suffix in (".cpp", ".cc", ".cxx")
    command = [clang, "-std=gnu++17" if cpp else "-std=gnu11", "-fsyntax-only",
               "-Xclang", "-ast-dump=json", *flags, str(source)]
    if not cpp:
        return json.loads(subprocess.check_output(command))

    # The C++ library alone can produce hundreds of MB of JSON.
    # A filter can return several consecutive JSON objects.
    tree = {"inner": []}
    decoder = json.JSONDecoder()
    filters = set(roots)
    for names in roots.values():
        filters.update(re.sub("Type$", "", name) for name in names)
    for name in sorted(filters):
        data = subprocess.check_output(command + ["-Xclang", "-ast-dump-filter=" + name]).decode()
        data = data.lstrip()
        while data:
            node, end = decoder.raw_decode(data)
            data = data[end:].lstrip()
            if node.get("kind") == "CXXMethodDecl" and name.endswith("::" + node["name"]):
                node["name"] = name
            tree["inner"].append(node)
    return tree


def check_members(filename, declared, saved, omitted, used, errors):
    for name in sorted(declared):
        key = (filename, name)
        if key in omitted:
            reason = omitted[key]
            used.add(key)  # another state function of the file may share the record
            if name in saved:
                errors.append(f"{filename}: {name} both saved and omitted")
            if reason[:2] == ["saved", "as"] and (len(reason) < 3 or "@" + reason[2] not in saved):
                errors.append(f"{filename}: {name} has no value named {' '.join(reason[2:])}")
        elif name not in saved:
            errors.append(f"{filename}: {name} is missing")
    for name in sorted(set(saved) - declared):
        if not name.startswith("@"):
            errors.append(f"{filename}: {name} does not exist")


def parts(sources, clang, flags, roots, omitted, used, errors):
    # Check each record under its own name. Follow calls across files for
    # the order of values between begin and end.
    functions = {}
    declared = {}
    entries = []
    for source in sources:
        names = roots.pop(source.name, {})  # {}: only helpers
        tree = syntax_tree(clang, source, flags, names)
        types = records(tree)
        for node in tree["inner"]:
            if node.get("kind") in ("FunctionDecl", "CXXMethodDecl") and first(node, "CompoundStmt"):
                functions[node["name"]] = node
        for function, records_to_check in names.items():
            if function not in functions:
                raise ValueError(f"{source.name}: no definition of {function}")
            if any(n.get("kind") == "MemberExpr" and n.get("name") == "begin"
                   for n in walk(functions[function])):
                entries.append(function)
            declared[function] = (source.name, {record + "." + field
                for record in records_to_check for field in own_members(types[record])})
    if roots:
        raise ValueError(f"Missing sources: {', '.join(roots)}")

    called = set()
    for function in entries:
        if function in called:
            continue
        # An error path may call end() early. Collect all calls up to the
        # next begin(), including the normal path after the error check.
        part = None
        for value in saved_fields(function, functions, set(), called):
            if isinstance(value, tuple):
                if part:
                    yield part[0], part[1], values
                part = value
                values = []
            elif part:
                values.append(value)
        if part:
            yield part[0], part[1], values

    for function, (filename, fields) in declared.items():
        if function not in called:
            errors.append(f"{filename}: {function} is not reached from a state part")
        # Each named function owns its own fields, including its private helpers.
        other_roots = set(declared) - {function}
        saved = [name for name in saved_fields(function, functions, other_roots, set())
                 if isinstance(name, str)]
        # A named C++ function owns the direct members of its records.
        saved = [name if name.startswith("@") else ".".join(name.split(".")[:2]) for name in saved]
        check_members(filename, fields, saved, omitted, used, errors)


def device_flags():
    flags = ["-DATHRILL_DEVICE_STANDALONE_TYPES", "-DATHRILL_DEVICE_TICK_SKIP", "-DATHRILL_HAKONIWA_PASSIVE"]
    for directory in ("include", "src", "src/net", "third_party/libfdt",
                      "targets/stm32/config", "board/common/src", "board/common/include"):
        flags.extend(["-I", str(ROOT / directory)])
    if sys.platform == "win32":
        flags.extend(["-I", str(ROOT / "compat/windows")])
    return flags


def check(sources, spec, clang, flags, roots, variant="passive"):
    omitted = read_spec(spec / "state-not-saved.txt", 3)
    versions = read_spec(spec / "state-versions.txt", 2)
    if spec == ROOT / "docs/spec":
        link = "hako_sensor_device_link_inproc.cpp"
        sensor = "hako_sensor_device_model.c"
        if roots and BUS in roots:
            omitted = {k: v for k, v in omitted.items() if k[0] == BUS}
            versions = {k: v for k, v in versions.items() if k[0] == "bus/athrill-device-bus"}
        elif roots and link in roots:
            optional = {"(host)": "-DHAKO_SENSOR_DEVICE_SENSOR_HOST",
                        "(extension)": "-DHAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME"}
            omitted = {k: v for k, v in omitted.items() if k[0] == link and
                       (v[-1] not in optional or any(f.startswith(optional[v[-1]]) for f in flags))}
            versions = {k: v for k, v in versions.items() if k[0] == "link/hakoniwa,in-process-link"}
        elif variant != "passive":
            omitted = {k: v for k, v in omitted.items() if k[0] == sensor and
                       (variant == "motor" or v[-1] != "(motor)")}
            versions = {k: v for k, v in versions.items() if k[0] == "hakoniwa,sensor-device-" + variant}
        else:
            omitted = {k: v for k, v in omitted.items() if k[0] not in (link, BUS) and
                       (k[0] != sensor or v[-1] not in ("(linked)", "(motor)"))}
            versions = {k: v for k, v in versions.items() if k[0] not in
                        ("bus/athrill-device-bus", "link/hakoniwa,in-process-link", "hakoniwa,sensor-device-motor",
                         "hakoniwa,sensor-device-linked")}
    errors = []
    seen = set()
    used = set()

    def check_version(kind, version, saved):
        key = (kind, str(version))
        if key in seen:
            errors.append(f"duplicate {kind} version {version}")
        seen.add(key)
        if key not in versions:
            errors.append(f"{kind} version {version} is missing from state-versions.txt")
        elif saved != versions[key]:
            errors.append(f"{kind} version {version} changed: {' '.join(saved)}")

    if roots:
        for kind, version, saved in parts(sources, clang, flags, roots, omitted, used, errors):
            check_version(kind, version, saved)
        sources = []
    for source in sources:
        source_flags = flags
        if source.name == "ev3_body.c":
            source_flags = flags + ["-DHAKO_ROBOT_RUNTIME_LINK"]
            for directory in ("src/models", "board/robot-runtime/src", "tests/ev3"):
                source_flags.extend(["-I", str(ROOT / directory)])
        tree = syntax_tree(clang, source, source_flags, {})
        for kind, version, fields, create, types, functions in schemas(tree, source, clang, source_flags):
            prefix = None
            if source.name == "hako_sensor_device_model.c":
                prefix = "HakoSensorModel"
                helpers = syntax_tree(clang, source.with_name("hako_sensor_history.c"), flags, {})
                functions.update({n["name"]: n for n in helpers["inner"] if n.get("kind") == "FunctionDecl"
                                  and first(n, "CompoundStmt")})
            saved = list(saved_fields(fields, functions, set(), prefix=prefix)) if fields else []
            roots = {name.split(".", 1)[0] for name in saved if not name.startswith("@")}
            if source.name == "ev3_body.c":
                roots.update(("WorldStep", "ParallelStep", "Ev3Motor", "Ev3Runtime",
                              "AthrillDeviceEv3Sample", "RobotLink"))
            if create:
                root = instance_type(functions[create], types)
                if root:
                    roots.add(root)
            if fields and not roots:
                raise ValueError(f"{source.name}: no state members found for {kind}")
            declared = {name for root in roots for name in members(types[root], root, types, roots)}
            check_members(source.name, declared, saved, omitted, used, errors)
            check_version(kind, version, saved)
    for filename, name in sorted(set(omitted) - used):
        errors.append(f"{filename}: omitted member {name} does not exist")
    for kind, version in sorted(set(versions) - seen):
        if not any(k == kind and int(v) > int(version) for k, v in seen):
            errors.append(f"{kind} version {version} has no state function")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sources", nargs="*", type=Path)
    parser.add_argument("--spec", type=Path, default=ROOT / "docs/spec")
    parser.add_argument("-I", action="append", default=[], help="include directory")
    parser.add_argument("-D", action="append", default=[], help="preprocessor definition")
    parser.add_argument("--root", nargs=3, action="append", default=[], metavar=("FILE", "FUNCTION", "RECORDS"),
                        help="state function and comma-separated record names, repeat for helpers in other files")
    args = parser.parse_args()
    clang = shutil.which("clang")
    if not clang:
        print("Skipping state fields: clang is not installed.")
        return 1 if os.environ.get("CI") else 77  # no unseen skip in CI
    roots = {}
    for filename, function, names in args.root:
        roots.setdefault(filename, {})[function] = names.split(",")
    if roots and not args.sources:
        parser.error("--root needs source files")
    sources = args.sources or sorted(
        path for folder in ("src", "board", "tests") for path in (ROOT / folder).rglob("*.c")
        if path.parent.name != "state" and "AthrillDeviceStateOps" in path.read_text(encoding="utf-8"))
    try:
        flags = ["-I" + path for path in args.I] + ["-D" + name for name in args.D]
        errors = check(sources, args.spec, clang, flags if roots else device_flags() + flags, roots)
        if not args.sources and not roots:
            errors.extend(check([ROOT / "src/bus" / BUS], args.spec, clang, device_flags() + flags,
                                {BUS: {name: list(records) for name, records in BUS_ROOTS.items()}}))
            linked = [f for f in device_flags() if f != "-DATHRILL_HAKONIWA_PASSIVE"]
            linked.extend("-DHAKO_SENSOR_DEVICE_" + name for name in ("INPROC", "DRONE", "SNAPSHOT"))
            sensor = [ROOT / "board/common/src/hako_sensor_device_model.c"]
            errors.extend(check(sensor, args.spec, clang, linked + flags, {}, "linked"))
            linked.append("-DHAKO_SENSOR_DEVICE_MOTOR_STATUS")
            errors.extend(check(sensor, args.spec, clang, linked + flags, {}, "motor"))
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        print(error, file=sys.stderr)
        return 1
    for error in errors:
        print(error, file=sys.stderr)
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
