"""No injected load goes into the observer. Matches the upstream torque step check."""
import numpy as np
from check_lid import Bench, evaluate, scripted

def check():
    b=Bench('NDO')
    assert b.observer is not None
    step=b.t.run
    load=np.array([1.,-.8,.3,.9,-.5,.1]*2)
    def plant(n):
        if 100<=b.elapsed<700:
            b.d.qfrc_applied[b.v]+=load
        step(n)
    b.t.run=plant
    for j in range(1300):
        b.step(b.q,np.zeros(16),np.zeros(16))
        if j in [90,680,1280]:
            error=max(abs(b.observer.estimate-(load if j==680 else 0)))
            print(j,error)
            assert error<.01
    b.reset()
    assert not np.any(b.observer.estimate)
    result=evaluate('NDO','reference',((*c,None,None) for c in scripted()))
    print(result)
    assert result['final_score']==100
if __name__=='__main__':check()
