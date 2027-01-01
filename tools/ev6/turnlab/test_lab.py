if __package__:
    from . import scenarios
else:
    import scenarios
import unittest
if __package__:
    from .compare import *
else:
    from compare import *

class Check(unittest.TestCase):
    def test_straight(self):
        for mode in range(3):
            tr=simulate(np.array([np.ones(400)*4,np.zeros(400)]),mode)
            np.testing.assert_allclose(tr[2:],0,atol=1e-10)

    def test_symmetry(self):
        v,k=scenarios.profiles()['right']
        for mode in range(3):
            a=simulate((v,k),mode)
            b=simulate((v,-k),mode)
            np.testing.assert_allclose(a[:2],b[:2].conjugate())
            np.testing.assert_allclose(a[2:],-b[2:])
            self.assertLessEqual(max(abs(a[-1])),1.000001)

    def test_feedback(self):
        p=np.array([np.ones(400)*4,np.zeros(400)])
        self.assertGreater(abs(simulate(p,0,bias=.2)[2,-1]),.19)
        self.assertLess(abs(simulate(p,2,bias=.2)[2,-1]),.1)
