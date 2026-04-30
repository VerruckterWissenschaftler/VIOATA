"""Compact table — one row per (sequence, algo), columns pi4/pi5."""
import csv

ALGOS = ['svo', 'vinsmono', 'openvins']
SHORT = {'svo': 'SVO', 'vinsmono': 'VM ', 'openvins': 'OV '}

def fseq(s):
    s = s.lower()
    if s.startswith('mh_'): return ('1', s)
    if s.startswith('v1_'): return ('2', s)
    if s.startswith('v2_'): return ('3', s)
    if s.startswith('tum'): return ('4', s)
    if s.startswith('eee') or s.startswith('sbs'): return ('5', s)
    if s.startswith('of_') or s.startswith('outdoor'): return ('6', s)
    return ('7', s)

def f(v):
    try: return float(v) if v else None
    except: return None

def fmt(v, w=6, p=2):
    if v is None: return '-'.rjust(w)
    return f"{v:.{p}f}".rjust(w)

def mxyz_fmt(v):
    if v is None: return '   -  '
    if v > 1e6: return f"{v/1e6:>4.1f}M!"
    if v > 1e3: return f"{v/1e3:>4.1f}k!"
    if v > 100: return f"{v:>5.0f} "
    return f"{v:>5.1f} "

rows = list(csv.DictReader(open('D:/VIOATA/results/master_results.csv', encoding='utf-8')))
data = {(r['sequence'], r['algorithm'], r['host']): r for r in rows}
seqs = sorted({r['sequence'] for r in rows}, key=fseq)

print(f"{'sequence':<18} {'algo':<3} | {'ape4':>6} {'cov4':>4} {'mxyz4':>6} | {'ape5':>6} {'cov5':>4} {'mxyz5':>6} |")
print('-' * 75)
prev_fam = None
for seq in seqs:
    fam = fseq(seq)[0]
    if prev_fam and fam != prev_fam:
        print('-' * 75)
    prev_fam = fam
    for algo in ALGOS:
        r4 = data.get((seq, algo, 'pi4'))
        r5 = data.get((seq, algo, 'pi5'))
        def cell(r):
            if not r: return '   -      -      -  '
            ape = f(r.get('ape_rmse_m'))
            cov = f(r.get('coverage_pct'))
            mxyz = f(r.get('max_xyz_m'))
            cov_s = f"{cov:>3.0f}%" if cov is not None else '   -'
            return f"{fmt(ape, 6, 2)} {cov_s} {mxyz_fmt(mxyz)}"
        print(f"{seq:<18} {SHORT[algo]} | {cell(r4)} | {cell(r5)} |")
