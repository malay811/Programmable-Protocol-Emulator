#!/usr/bin/env python3
"""pe_asm.py - assembler for the pe_sm protocol engine (reconstructed).

Encoding follows rtl/pe_sm.v exactly (16-bit word: [15:13] op, [12:8] delay, [7:0] operands).

Source syntax (PIO-like):
    .program name
    .origin N                  first address of this program in the shared 32-word imem
    .out  BASE COUNT right|left
    .set  BASE COUNT
    .in   BASE right|left
    .jmp_pin N
    .pull_thresh N
    .wrap_target / .wrap
    label:
    instr args [delay]         ; comment

Usage:
    python3 pe_asm.py file1.pio [file2.pio ...]       prints words + Verilog localparams
    python3 pe_asm.py --hex out.hex file1.pio ...     also writes a 32-line hex image
"""
import re
import sys

OP = dict(jmp=0, wait=1, IN=2, out=3, pp=4, mov=5, nop=6, set=7)
JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
IN_SRC = dict(pins=0, x=1, y=2, null=3, isr=6, osr=7)
OUT_DST = dict(pins=0, x=1, y=2, null=3, pindirs=4, pc=5, isr=6)
MOV_DST = dict(pins=0, x=1, y=2, pindirs=3, pc=5, isr=6, osr=7)
MOV_SRC = dict(pins=0, x=1, y=2, null=3, status=5, isr=6, osr=7)
SET_DST = dict(pins=0, x=1, y=2, pindirs=4)


class AsmError(Exception):
    pass


def num(s):
    s = s.strip()
    return int(s, 0)


def word(op, delay, operands):
    if not 0 <= delay <= 31:
        raise AsmError(f"delay {delay} out of range 0..31")
    return (op << 13) | (delay << 8) | (operands & 0xFF)


def assemble(path):
    prog = dict(name=None, origin=0, out=(0, 0, 1), set=(0, 0), inn=(0, 1),
                jmp_pin=0, pull_thresh=32, wrap_target=None, wrap=None)
    lines, labels = [], {}
    # pass 1: directives, labels, addresses
    for ln, raw in enumerate(open(path), 1):
        text = raw.split(";")[0].split("//")[0].strip()
        if not text:
            continue
        if text.startswith("."):
            parts = text.split()
            d = parts[0]
            if d == ".program":
                prog["name"] = parts[1]
            elif d == ".origin":
                prog["origin"] = num(parts[1])
            elif d == ".out":
                prog["out"] = (num(parts[1]), num(parts[2]), 1 if parts[3] == "right" else 0)
            elif d == ".set":
                prog["set"] = (num(parts[1]), num(parts[2]))
            elif d == ".in":
                prog["inn"] = (num(parts[1]), 1 if parts[2] == "right" else 0)
            elif d == ".jmp_pin":
                prog["jmp_pin"] = num(parts[1])
            elif d == ".pull_thresh":
                prog["pull_thresh"] = num(parts[1])
            elif d == ".wrap_target":
                prog["wrap_target"] = prog["origin"] + len(lines)
            elif d == ".wrap":
                prog["wrap"] = prog["origin"] + len(lines) - 1
            else:
                raise AsmError(f"{path}:{ln}: unknown directive {d}")
            continue
        m = re.match(r"^(\w+):\s*(.*)$", text)
        if m:
            labels[m.group(1)] = prog["origin"] + len(lines)
            text = m.group(2)
            if not text:
                continue
        lines.append((ln, text))

    if prog["wrap_target"] is None:
        prog["wrap_target"] = prog["origin"]
    if prog["wrap"] is None:
        prog["wrap"] = prog["origin"] + len(lines) - 1

    # pass 2: encode
    words = []
    for ln, text in lines:
        try:
            delay = 0
            m = re.search(r"\[(\d+)\]\s*$", text)
            if m:
                delay = int(m.group(1))
                text = text[: m.start()].strip()
            mnem, _, rest = text.partition(" ")
            mnem = mnem.lower()
            args = [a.strip().lower() for a in rest.split(",")] if rest.strip() else []

            if mnem == "jmp":
                if len(args) == 1:
                    toks = args[0].split()
                    cond, target = ("", toks[0]) if len(toks) == 1 else (toks[0], toks[1])
                else:
                    cond, target = args[0], args[1]
                addr = labels[target] if target in labels else num(target)
                w = word(OP["jmp"], delay, (JMP_COND[cond] << 5) | (addr & 31))
            elif mnem == "wait":
                pol, src, idx = rest.split()
                srcv = {"gpio": 0, "pin": 1}[src.lower()]
                w = word(OP["wait"], delay, (int(pol) << 7) | (srcv << 5) | (num(idx) & 7))
            elif mnem == "in":
                n = num(args[1])
                w = word(OP["IN"], delay, (IN_SRC[args[0]] << 5) | (n & 31))
            elif mnem == "out":
                n = num(args[1])
                w = word(OP["out"], delay, (OUT_DST[args[0]] << 5) | (n & 31))
            elif mnem in ("push", "pull"):
                blk = 0 if (args and args[0] == "noblock") else 1
                w = word(OP["pp"], delay, ((1 if mnem == "pull" else 0) << 7) | (blk << 5))
            elif mnem == "mov":
                dst, src = args
                op = 0
                if src[0] in "!~":
                    op, src = 1, src[1:]
                elif src.startswith("::"):
                    op, src = 2, src[2:]
                w = word(OP["mov"], delay, (MOV_DST[dst] << 5) | (op << 3) | MOV_SRC[src])
            elif mnem == "set":
                v = num(args[1])
                if not 0 <= v <= 31:
                    raise AsmError("set value must be 0..31")
                w = word(OP["set"], delay, (SET_DST[args[0]] << 5) | v)
            elif mnem == "nop":
                w = word(OP["nop"], delay, 0)
            else:
                raise AsmError(f"unknown instruction {mnem}")
        except (KeyError, ValueError, IndexError) as e:
            raise AsmError(f"{path}:{ln}: cannot parse '{text}' ({e})")
        words.append((w, text, delay))
    return prog, words


def main(argv):
    hex_out = None
    if argv and argv[0] == "--hex":
        hex_out, argv = argv[1], argv[2:]
    imem = [0xC000] * 32          # NOP everywhere else
    used = [None] * 32
    for path in argv:
        prog, words = assemble(path)
        name = prog["name"].upper()
        for i, (w, text, d) in enumerate(words):
            a = prog["origin"] + i
            if a > 31:
                raise AsmError(f"{name}: program runs past address 31")
            if used[a]:
                raise AsmError(f"{name}: address {a} already used by {used[a]}")
            used[a] = name
            imem[a] = w
            print(f"// {a:2d}: {w:04X}   {text}" + (f" [{d}]" if d else ""))
        ob, oc, osr = prog["out"]
        sb, sc = prog["set"]
        ib, isr = prog["inn"]
        for k, v in [("START", prog["origin"]), ("WRAP_BOTTOM", prog["wrap_target"]),
                     ("WRAP_TOP", prog["wrap"]), ("OUT_BASE", ob), ("OUT_COUNT", oc),
                     ("SET_BASE", sb), ("SET_COUNT", sc), ("IN_BASE", ib),
                     ("JMP_PIN", prog["jmp_pin"]), ("OUT_SHIFT_RIGHT", osr),
                     ("IN_SHIFT_RIGHT", isr), ("PULL_THRESH", prog["pull_thresh"])]:
            print(f"    localparam {name}_{k} = {v};")
    free = used.count(None)
    print(f"// imem words used: {32 - free}/32, free: {free}")
    if hex_out:
        with open(hex_out, "w") as fh:
            fh.write("\n".join(f"{w:04X}" for w in imem) + "\n")


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except AsmError as e:
        sys.exit(f"error: {e}")
