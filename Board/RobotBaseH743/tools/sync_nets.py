"""Cross-check and sync pad nets of the PCB against the schematic netlist (kicadsexpr).

Any pad whose existing net differs from the schematic (other than unnamed -> unconnected-*)
is reported as a real mismatch. Usage: python sync_nets.py netlist.net board.kicad_pcb
"""
import re, sys
import pcbnew


def main(netfile, pcbfile):
    import os
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from build_sch import parse, find, first
    root = parse(open(netfile, encoding='utf-8').read())
    want = {}
    for net in find(first(root, 'nets'), 'net'):
        name = first(net, 'name')[1]
        for nd in find(net, 'node'):
            want[(first(nd, 'ref')[1], first(nd, 'pin')[1])] = name
    board = pcbnew.LoadBoard(pcbfile)
    nets = {n: board.FindNet(n) for n in set(want.values())}
    real, synced = [], 0
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for p in fp.Pads():
            key = (ref, p.GetNumber())
            if key not in want:
                continue
            cur, new = p.GetNetname(), want[key]
            if cur == new:
                continue
            if cur and not new.startswith('unconnected-'):
                real.append((ref, p.GetNumber(), cur, new))
                continue
            if cur:
                real.append((ref, p.GetNumber(), cur, new))
                continue
            ni = nets.get(new)
            if ni is None:
                ni = pcbnew.NETINFO_ITEM(board, new)
                board.Add(ni)
                nets[new] = ni
            p.SetNet(ni)
            synced += 1
    print(f'schematic nodes={len(want)} pads synced to unconnected-* nets={synced} real mismatches={len(real)}')
    for r in real:
        print('  MISMATCH', r)
    board.Save(pcbfile)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
