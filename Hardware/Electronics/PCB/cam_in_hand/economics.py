"""USD planning model. Missing cost inputs never count as zero."""
from decimal import Decimal as D
import csv
from verify import A, ROOT, footprint_data, rows
import re


def costs():
    fp = footprint_data(A.with_suffix('.kicad_pcb').read_text())
    parts=rows('A5/PURCHASING.csv','Reference')
    pads=[p for r,(_,_,body) in fp.items() if r in parts for p in
          re.findall(r'\(pad "[^"]*" (smd|thru_hole) ',body)]
    solder=D('0.0016')*pads.count('smd')+D('0.0164')*pads.count('thru_hole')
    setup=D('51.12')+D('16.42')
    with (ROOT/'A5/COST_INPUTS.csv').open() as f:
        for row in csv.DictReader(f):
            n=int(row.pop('Quantity'))
            known=sum(D(r['Unit_USD'])*int(r['Qty']) for r in parts.values() if r['Unit_USD'])
            missing=[k for k,v in row.items() if not v]
            missing_parts=sum(not r['Unit_USD'] for r in parts.values())
            if missing_parts:
                missing.append(f'{missing_parts} purchase positions')
            partial=setup+n*(solder+known)+sum(D(v) for v in row.values() if v)
            print(n,'wrist setup',setup,'wrist joints/unit',solder,'known subtotal',partial,
                  'landed/unit', 'UNKNOWN' if missing else partial/n, 'missing',missing)


if __name__=='__main__':
    costs()
