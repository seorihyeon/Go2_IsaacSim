import json
from pathlib import Path
R=Path(__file__).resolve().parent;m=json.loads((R/'response_model.json').read_text())
def flat(v):return [x for row in v for x in row] if isinstance(v[0],list) else v
keys={'mean':'mean','scale':'scale','center':'center','radius':'radius','uscale':'uscale','w0':'layers.0.weight','b0':'layers.0.bias','w1':'layers.2.weight','b1':'layers.2.bias','w2':'layers.4.weight','b2':'layers.4.bias'}
text='#pragma once\nnamespace go2_command { namespace weights_refit {\n'
for name,key in keys.items():
    vals=flat(m[key]);text+='inline constexpr double '+name+'['+str(len(vals))+']={'+','.join(format(v,'.10g') for v in vals)+'};\n'
text+='}}\n';(R/'response_weights_refit.hpp').write_text(text,encoding='utf-8')
