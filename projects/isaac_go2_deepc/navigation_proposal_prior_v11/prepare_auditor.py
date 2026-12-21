from pathlib import Path
R=Path(__file__).resolve().parent
s=(R/'verify_v10.py').read_text();s=s.replace('def verify_frame(path,obs,res,model):','def verify_frame(path,obs,res,model,expected_raw):')
old="    close(critic+gamma,cost,.0005);weights=softmax(cost,m['temperature']);close(weights,a['weights'].ravel(),2e-5)"
new="""    contract=C_MODES_BY_ID[expected_raw];assert method==contract['body_id']
    close(a['score_policy'].ravel(),[expected_raw,contract['body_id'],contract['score_policy'],1/2000])
    legacy=a['legacy_total_cost'].ravel().astype(float);close(critic+gamma,legacy,.0005)
    np.testing.assert_array_equal(a['same_bank_legacy_policy_cost'].ravel(),legacy)
    np.testing.assert_array_equal(a['same_bank_prior_policy_cost'].ravel(),critic)
    close(a['legacy_cross_score'].ravel(),legacy-critic,.0005)
    # Exact restored float32 critic base, not cancellation after subtracting gamma.
    np.testing.assert_array_equal(cost,critic if contract['score_policy']==1 else legacy)
    weights=softmax(cost,m['temperature']);close(weights,a['weights'].ravel(),2e-5)"""
assert s.count(old)==1;s=s.replace(old,new)
s=s.replace("R=Path(__file__).resolve().parent","R=Path(__file__).resolve().parent\nC_MODES=json.loads((R/'controller_contract.json').read_text())['modes']\nC_MODES_BY_ID={value['raw_id']:value for value in C_MODES.values()}")
s=s.replace("        key=int(read(path)['arrays']['sync'].ravel()[0]);metrics.append(verify_frame(path,obs[key],res[key],model))","        key=int(read(path)['arrays']['sync'].ravel()[0]);expected_raw=C_MODES[json.loads((folder/'result.json').read_text())['mode']]['raw_id'];metrics.append(verify_frame(path,obs[key],res[key],model,expected_raw))")
s=s.replace('VERIFIED_V10','VERIFIED_V11');(R/'verify_v11.py').write_text(s,encoding='utf-8')
print('V11_AUDITOR_WRITTEN')
