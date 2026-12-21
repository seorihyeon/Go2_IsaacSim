from pathlib import Path
import json,re
HERE=Path(__file__).resolve().parent
c=json.loads((HERE/'controller_contract.json').read_text());g=json.loads((HERE/'geometry_profiles.json').read_text())[c['geometry_profile']]
b=g['bounds'];p=g['padding_m'];bounds=[b[0]-p,b[1]+p,b[2]-p,b[3]+p]
yaml=(HERE/'nav2.yaml').read_text();thresholds=[float(re.search(r'min_'+axis+r'_velocity_threshold:\s*([0-9.]+)',yaml).group(1)) for axis in ['x','y','theta']]
header='#pragma once\n#include <array>\nnamespace go2_contract {\n'
header+='inline constexpr std::array<double,4> footprint={' + ','.join(map(repr,bounds))+'};\n'
header+='inline constexpr std::array<double,3> velocity_thresholds={'+','.join(map(repr,thresholds))+'};\n'
header+='inline constexpr double planar_norm='+repr(c['planar_norm'])+';\n}\n'
(HERE/'contract_generated.hpp').write_text(header,encoding='utf-8',newline='\n')
