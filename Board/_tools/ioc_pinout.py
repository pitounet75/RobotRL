#!/usr/bin/env python3
"""Genere PINOUT.md : brochage du MCU d'une carte, en croisant le .ioc et le schema KiCad.

Usage :
    python Board/_tools/ioc_pinout.py <carte.ioc> <carte.kicad_sch> [-o PINOUT.md] [--ref U1] [--check]

- Le .ioc (CubeMX) dit ce que fait chaque broche : fonction (Signal) et nom (GPIO_Label).
- Le schema KiCad dit ou elle est branchee : numero de broche du boitier et nom du net.
  La netlist est exportee avec kicad-cli (KiCad >= 7), qui resout aussi les feuilles hierarchiques.

Chaque broche recoit un statut :
  ok             le net KiCad porte le nom ou la fonction du .ioc
  a verifier     les deux sont renseignes mais les noms different
  non cable      configuree dans le .ioc, mais sans net dans le schema
  hors .ioc      branchee a un net dans le schema, mais libre dans le .ioc

--check : code de sortie 1 s'il reste des broches "a verifier" ou "non cable".
Sans dependance (bibliotheque standard seulement).
"""

from __future__ import annotations

import argparse
import datetime
import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

PORT_RE = re.compile(r"^P([A-K])(\d+)(_C)?")
POWER_RE = re.compile(r"^(VDD|VSS|VCAP|VREF|VBAT|VDDA|VSSA|VDDLDO|VDDUSB|VDD33USB|VDDSMPS|VLXSMPS|VFBSMPS|GND|PDR_ON)")


def port_of(name: str) -> str | None:
    """'PA13\\ (JTMS/SWDIO)' ou 'PH0-OSC_IN' ou 'PC2_C' → 'PA13', 'PH0', 'PC2_C'."""
    m = PORT_RE.match(name.replace("\\", "").strip())
    return f"P{m.group(1)}{m.group(2)}{m.group(3) or ''}" if m else None


def port_key(port: str) -> tuple:
    m = PORT_RE.match(port)
    return (m.group(1), int(m.group(2)), m.group(3) or "") if m else ("~", 0, port)


def norm(s: str) -> str:
    return re.sub(r"[^A-Z0-9]", "", s.upper())


# Ecritures CubeMX → ecritures courantes dans un schema (comparaison seulement).
ALIASES = [
    (r"^ADCX_", "ADC?_"),          # CubeMX ecrit ADCx quand plusieurs ADC partagent l'entree
    (r"^GPXTI", "GPIO_EXTI"),      # GPIO en interruption externe
    (r"^RCC_OSC_?IN$", "OSCIN"), (r"^RCC_OSC_?OUT$", "OSCOUT"),
    (r"_FS_", "_"), (r"_DM$", "_D[MN]"),   # USB_OTG_FS_DM ≈ USB_OTG_DN
    (r"^DEBUG_JT[A-Z]+-", ""),     # DEBUG_JTMS-SWDIO → SWDIO
]


def matches(ioc_name: str, net: str) -> bool:
    """Vrai si le nom du .ioc et le net KiCad designent visiblement le meme signal."""
    if not ioc_name or not net:
        return False
    n, c = norm(net), norm(ioc_name)
    if c == n or c in n or n in c:
        return True
    pat = ioc_name.upper()
    for src, dst in ALIASES:
        pat = re.sub(src, dst, pat)
    rx = re.escape(norm(pat.replace("?", "Q").replace("[MN]", "W"))).replace("Q", "[0-9]").replace("W", "[MN]")
    return re.search(rx, n) is not None


# ---------------------------------------------------------------- .ioc
def parse_ioc(path: Path) -> tuple[dict[str, dict[str, str]], dict[str, str]]:
    pins: dict[str, dict[str, str]] = {}
    mcu: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "=" not in line:
            continue
        key, val = line.split("=", 1)
        if key in ("Mcu.Name", "Mcu.UserName", "Mcu.Package"):
            mcu[key] = val
            continue
        if "." not in key:
            continue
        head, attr = key.rsplit(".", 1)
        port = port_of(head)
        if port is None or attr not in ("Signal", "GPIO_Label", "Mode", "GPIO_PuPd", "GPIOParameters"):
            continue
        pins.setdefault(port, {})[attr] = val.strip()
    return pins, mcu


# ---------------------------------------------------------------- KiCad
def find_kicad_cli() -> str:
    env = os.environ.get("KICAD_CLI")
    if env:
        return env
    found = shutil.which("kicad-cli")
    if found:
        return found
    cands = sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\kicad-cli.exe"))
    if cands:
        return cands[-1]
    raise SystemExit("kicad-cli introuvable : installer KiCad >= 7 ou definir KICAD_CLI")


def export_netlist(sch: Path) -> str:
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "board.net"
        res = subprocess.run(
            [find_kicad_cli(), "sch", "export", "netlist", "--format", "kicadsexpr", "-o", str(out), str(sch)],
            capture_output=True, text=True,
        )
        if not out.exists():
            raise SystemExit(f"kicad-cli a echoue :\n{res.stdout}\n{res.stderr}")
        warnings = [l for l in (res.stdout + res.stderr).splitlines() if l.strip()]
        for w in warnings:
            print(f"[kicad-cli] {w}")
        return out.read_text(encoding="utf-8")


def parse_netlist(text: str, ref: str | None) -> tuple[str, str, dict[str, tuple[str, str]]]:
    """→ (ref du MCU, valeur, {numero de broche: (nom de broche, net)})."""
    if ref is None:
        for m in re.finditer(r'\(comp\s+\(ref "([^"]+)"\)\s+\(value "([^"]+)"\)', text):
            if m.group(2).upper().startswith("STM32"):
                ref = m.group(1)
                break
        if ref is None:
            raise SystemExit("aucun composant STM32* dans le schema : preciser --ref")
    value = ""
    m = re.search(r'\(comp\s+\(ref "%s"\)\s+\(value "([^"]+)"\)' % re.escape(ref), text)
    if m:
        value = m.group(1)

    pins: dict[str, tuple[str, str]] = {}
    nets_part = text[text.find("(nets"):]
    for net in re.finditer(r'\(net\s+\(code "[^"]*"\)\s+\(name "([^"]*)"\)(.*?)(?=\(net\s+\(code|\Z)', nets_part, re.S):
        name = net.group(1)
        for node in re.finditer(
            r'\(node\s+\(ref "([^"]+)"\)\s+\(pin "([^"]+)"\)(?:\s+\(pinfunction "([^"]*)"\))?', net.group(2)
        ):
            if node.group(1) == ref:
                pins[node.group(2)] = (node.group(3) or "", name)
    return ref, value, pins


def clean_net(name: str) -> str:
    if name.startswith("unconnected-") or name.startswith("Net-("):
        return ""
    return name.rsplit("/", 1)[-1]  # chemin hierarchique /Feuille/NOM → NOM


# ---------------------------------------------------------------- croisement
def status(port: str | None, ioc: dict[str, str], net: str, pin_name: str) -> str:
    sig, label = ioc.get("Signal", ""), ioc.get("GPIO_Label", "")
    if POWER_RE.match(pin_name) or port is None:
        return ""
    if not sig and not net:
        return ""
    if sig and not net:
        return "non cable"
    if net and not sig:
        return "hors .ioc"
    if matches(label, net) or matches(sig, net):
        return "ok"
    return "a verifier"


ICON = {"ok": "✅ ok", "a verifier": "⚠️ à vérifier", "non cable": "❌ non câblé", "hors .ioc": "➖ hors .ioc", "": ""}


def build(ioc_path: Path, sch_path: Path, ref: str | None) -> tuple[str, dict[str, int]]:
    ioc_pins, mcu = parse_ioc(ioc_path)
    ref, value, kpins = parse_netlist(export_netlist(sch_path), ref)

    rows, power = [], []
    seen_ports = set()
    for num, (pin_name, net_raw) in kpins.items():
        port = port_of(pin_name)
        net = clean_net(net_raw)
        if port is None and (POWER_RE.match(pin_name) or not pin_name.startswith("P")):
            power.append((int(num) if num.isdigit() else 9999, num, pin_name, net))
            continue
        seen_ports.add(port)
        info = ioc_pins.get(port, {})
        st = status(port, info, net, pin_name)
        rows.append((port_key(port) if port else ("~", 0, pin_name), num, port or pin_name, pin_name,
                     info.get("Signal", ""), info.get("GPIO_Label", ""), net, st))
    # broches configurees dans le .ioc mais absentes du symbole KiCad
    for port, info in ioc_pins.items():
        if port not in seen_ports and info.get("Signal"):
            rows.append((port_key(port), "?", port, "", info.get("Signal", ""), info.get("GPIO_Label", ""),
                         "", "non cable"))
    rows.sort()
    power.sort()

    counts: dict[str, int] = {}
    for r in rows:
        counts[r[7]] = counts.get(r[7], 0) + 1

    mcu_ioc = mcu.get("Mcu.UserName") or mcu.get("Mcu.Name", "?")
    lines = [
        f"# Brochage — {sch_path.stem}",
        "",
        "> Fichier **généré** par `Board/_tools/ioc_pinout.py` : ne pas éditer à la main.",
        f"> Régénérer : `python Board/_tools/ioc_pinout.py {ioc_path.as_posix()} {sch_path.as_posix()}`",
        "",
        f"- MCU dans le `.ioc` : **{mcu_ioc}** ({mcu.get('Mcu.Package', '?')}) — `{ioc_path.name}`",
        f"- MCU dans le schéma : **{value}** (`{ref}`) — `{sch_path.name}`",
    ]
    if norm(mcu_ioc)[:11] != norm(value)[:11]:
        lines.append(f"- ⚠️ Références différentes : `{mcu_ioc}` (ioc) vs `{value}` (schéma). "
                     "Même boîtier et même brochage si seul le suffixe mémoire change (VG = 1 Mo, VI = 2 Mo).")
    lines += [
        f"- Généré le {datetime.date.today().isoformat()}",
        "",
        "| Statut | Nombre | Signification |",
        "|---|---|---|",
        f"| ✅ ok | {counts.get('ok', 0)} | le net KiCad porte le nom ou la fonction du `.ioc` |",
        f"| ⚠️ à vérifier | {counts.get('a verifier', 0)} | les deux sont renseignés mais les noms diffèrent |",
        f"| ❌ non câblé | {counts.get('non cable', 0)} | configurée dans le `.ioc`, sans net dans le schéma |",
        f"| ➖ hors .ioc | {counts.get('hors .ioc', 0)} | branchée dans le schéma, libre dans le `.ioc` |",
        "",
    ]
    todo = [r for r in rows if r[7] in ("a verifier", "non cable")]
    if todo:
        lines += ["## À regarder", "", "| Broche | Port | Fonction (.ioc) | Nom (.ioc) | Net (KiCad) | Statut |",
                  "|---|---|---|---|---|---|"]
        lines += [f"| {r[1]} | {r[2]} | {r[4]} | {r[5]} | {r[6]} | {ICON[r[7]]} |" for r in todo]
        lines.append("")
    lines += ["## Par port", "", "| Port | Broche | Fonction (.ioc) | Nom (.ioc) | Net (KiCad) | Statut |",
              "|---|---|---|---|---|---|"]
    lines += [f"| {r[2]} | {r[1]} | {r[4]} | {r[5]} | {r[6]} | {ICON[r[7]]} |" for r in rows]
    used = [r for r in rows if r[4] or r[6]]
    lines += ["", "## Par fonction", "", "| Fonction (.ioc) | Nom (.ioc) | Port | Broche | Net (KiCad) |",
              "|---|---|---|---|---|"]
    lines += [f"| {r[4] or '—'} | {r[5]} | {r[2]} | {r[1]} | {r[6]} |"
              for r in sorted(used, key=lambda r: (r[4] == "", r[4], r[5], r[0]))]
    lines += ["", "## Alimentation et broches spéciales", "", "| Broche | Nom | Net (KiCad) |", "|---|---|---|"]
    lines += [f"| {num} | {name} | {net or '—'} |" for _, num, name, net in power]
    lines.append("")
    return "\n".join(lines), counts


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("ioc", type=Path)
    ap.add_argument("sch", type=Path, help="schema racine (.kicad_sch)")
    ap.add_argument("-o", "--out", type=Path, default=None, help="defaut : PINOUT.md a cote du .ioc")
    ap.add_argument("--ref", default=None, help="reference du MCU (defaut : le premier STM32*)")
    ap.add_argument("--check", action="store_true", help="code 1 s'il reste des broches a verifier / non cablees")
    a = ap.parse_args()
    md, counts = build(a.ioc, a.sch, a.ref)
    out = a.out or a.ioc.with_name("PINOUT.md")
    out.write_text(md, encoding="utf-8")
    print(f"[OK] {out}  —  " + ", ".join(f"{k or 'sans objet'}: {v}" for k, v in sorted(counts.items())))
    bad = counts.get("a verifier", 0) + counts.get("non cable", 0)
    return 1 if a.check and bad else 0


if __name__ == "__main__":
    sys.exit(main())
