"""Net renames, symbol links and title block for the V2 PCB.

Usage: python finalize_pcb.py tools_dir in.kicad_pcb out.kicad_pcb v2_result.json
"""
import json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from common import sym_uuid

tools, src, dst, res_path = sys.argv[1:5]
res = json.load(open(res_path))
b = pcbnew.LoadBoard(src)
for old, new in (('/TIM5CHAN3', '/TIM2CHAN3'), ('/TIM5CHAN4', '/TIM2CHAN4')):
    o = b.FindNet(old)
    n = pcbnew.NETINFO_ITEM(b, new)
    b.Add(n)
    cnt = 0
    for it in list(b.GetTracks()) + [p for f in b.GetFootprints() for p in f.Pads()] + list(b.Zones()):
        if it.GetNetCode() == o.GetNetCode():
            it.SetNet(n)
            cnt += 1
    print(f'{old} -> {new}: {cnt} items')
for f in b.GetFootprints():
    if f.GetReference() in res['parts']:
        f.SetPath(pcbnew.KIID_PATH('/' + sym_uuid(f.GetReference())))
tb = b.GetTitleBlock()
tb.SetTitle('RobotBaseH743 V2')
tb.SetRevision('V2')
tb.SetDate('2026-12-13')
b.Save(dst)
