import json
rows = json.load(open('floor_results_03.json')) + json.load(open('floor_results_12.json'))
rows.sort(key=lambda r: (r['plant'] != 'refit', r['arm0_deg'], r['umax']))
L = ['| plant | arm0 [deg] | duty ceiling | catch time [s] | arm reversals (duty sign changes) | arm max [deg] | LQR holds | restarts |', '|---|---|---|---|---|---|---|---|']
for r in rows:
    v = r['verify']
    L.append(f"| {r['plant']} | {r['arm0_deg']:.0f} | {r['umax']} | {v.get('t', float('nan')):.3f} | {v.get('reversals')} | {v.get('arm_max_deg', 0):.1f} | {v.get('holds')} | {r['restarts']} |" if v.get('ok') else f"| {r['plant']} | {r['arm0_deg']:.0f} | {r['umax']} | no catch ({v}) | | | | {r['restarts']} |")
open('floor_table.md', 'w').write('\n'.join(L))
print('\n'.join(L))
