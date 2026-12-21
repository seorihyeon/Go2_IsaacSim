from pathlib import Path
import hashlib,json
from configuration import parameters
R=Path(__file__).resolve().parent;B=R.parent/'navigation_command_model_v10'
names=['command_core.hpp','response_weights.hpp','response_model.json','response_model.pt','selection_runtime.hpp','selection_core.hpp','contract_generated.hpp','CMakeLists.txt','run_navigation.py','nav_server.py','configuration.py','layout.py','missions.py','scanner.py','footprint.py','geometry_profiles.json','runtime_geometry.py','robot_envelope.py','stopping.py','clock_math.py','nav_launch.py','navigate.xml','start_nav.sh']
digests={}
for name in names:
    assert (R/name).read_bytes()==(B/name).read_bytes(),name;digests[name]=hashlib.sha256((R/name).read_bytes()).hexdigest()
s=(R/'instrumented/optimizer.cpp').read_text();s=s.replace('  const xt::xtensor<float,1> critic_base=costs_; // deep copy, never an expression alias\n','');start=s.index('  go2_trace::sink.one("legacy_total_cost",costs_);');end=s.index('  go2_trace::sink.one("total_cost",costs_);',start);s=s[:start]+s[end:]
assert s==(B/'instrumented/optimizer.cpp').read_text(),'Changes outside score block'
c=json.loads((R/'controller_contract.json').read_text());old=json.loads((B/'controller_contract.json').read_text());c.pop('modes');c.pop('score_policy_names');old.pop('methods');assert c==old
base_protocol=json.loads((B/'protocol.json').read_text());yamlhash=hashlib.sha256(parameters('original').encode()).hexdigest()
for mode in ['original','identified','prior']:assert hashlib.sha256(parameters(mode).encode()).hexdigest()==yamlhash
assert yamlhash==base_protocol['effective_yaml_sha256']['original']
for name in ['sync_gate.hpp','proposal_score.hpp','score_contract.hpp','command_core.hpp','selection_runtime.hpp','response_weights.hpp','selection_core.hpp','contract_generated.hpp','trace_sink.hpp']:assert (R/name).read_bytes()==(R/'instrumented'/name).read_bytes(),name
(R/'evidence/source_scope_audit.json').write_text(json.dumps(dict(unchanged_sha256=digests,optimizer_changes_only_score_block=True,physical_contract_equal=True,effective_yaml_sha256=yamlhash,all_primary_yaml_exact_v10=True,header_copies_equal=True),indent=2),encoding='utf-8');print('SOURCE_SCOPE_UNCHANGED_MODEL_SAMPLER_CONSTRAINTS_PASS')
