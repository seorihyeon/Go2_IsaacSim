"""Hand-calculated model checks and native-array cross-checks."""
from pathlib import Path
import sys,json,math
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8';sys.path.insert(0,str(BASE))
from trace_io import np,read,candidates,META
from analyze_existing import model_rollout

def main():
    commands=np.array([[-.15,0,0]]*3)
    normal=model_rollout([0,0,0],[0,0,0],commands)
    lagged=model_rollout([0,0,0],[0,0,0],commands,True)
    np.testing.assert_allclose(normal[:,0],[-.006,-.018,-.033],atol=1e-14,rtol=0)
    np.testing.assert_allclose(lagged[:,0],[0,-.006,-.018],atol=1e-14,rtol=0)
    north=model_rollout([0,0,math.pi/2],[0,0,0],[[.1,0,0]])
    np.testing.assert_allclose(north[0,:2],[0,.006],atol=1e-14,rtol=0)
    # A wrong no-delay implementation must differ from the measured Nav2 tensor.
    frame=read(BASE/'results/eval8141_original_reverse_goal_baseline_optimizer/cycle_1.bin.gz');a=frame['arrays'];m=dict(zip(META,a['metadata'].ravel()))
    bank=candidates(a);pose=[m['x'],m['y'],m['yaw']];v=[m['speed_vx'],m['speed_vy'],m['speed_wz']]
    errors=[];wrong=[]
    for candidate in [0,125,909,1638]:
        prediction=model_rollout(pose,v,bank[candidate],True)
        native=np.stack([a['trajectory_x'][candidate],a['trajectory_y'][candidate],a['trajectory_yaw'][candidate]],axis=-1)
        errors.append(float(np.max(np.abs(prediction-native))))
        wrong.append(float(np.max(np.abs(model_rollout(pose,v,bank[candidate])-native))))
    assert max(errors)<2e-5 and max(wrong)>.001
    summary=json.loads((ROOT/'results/existing_summary.json').read_text());audits=[]
    for trial in summary:
        original=json.loads((BASE/'results'/trial['source']/'selection_audit.json').read_text())
        assert original['summary']['verdict']=='navigation_aborted' and original['summary']['navigation_error_code']==105
        assert len(original['frames'])==trial['frames']
        audits.append(dict(source=trial['source'],input_eligible_but_collision_empty=sum(f['mask_diagnostics']['all_input']>0 and f['valid']==0 for f in original['frames']),
            input_valid_candidates=sum(f['mask_diagnostics']['all_input'] for f in original['frames']),
            collision_valid_candidates=sum(f['valid'] for f in original['frames'])))
    out=dict(hand_calculation_pass=True,correct_model_max_native_tensor_error=max(errors),wrong_no_lag_model_max_error=max(wrong),
        wrong_model_rejected=True,trials=audits)
    (ROOT/'results/analysis_checks.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
    print('HAND_MODEL_NATIVE_TENSOR_WRONG_MODEL_REJECTION_PASS',max(errors),max(wrong))
if __name__=='__main__':main()
