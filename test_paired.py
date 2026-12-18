import unittest
from paired import *
class Tests(unittest.TestCase):
    def test_limits(self):
        self.assertEqual([budget(i) for i in (3,4,8,9,15,16)],[2,3,3,5,5,10])
    def test_miss(self):
        np.testing.assert_allclose(score(np.zeros(3),[0,1,2],.1),np.array([1,.1,.01])/1.11)
        with self.assertRaises(ValueError):score(np.zeros(2),[0,1],0)
    def test_ambiguity(self):
        np.testing.assert_allclose(metrics(np.array([1.])),[0]*4)
        np.testing.assert_allclose(metrics(np.array([.5,.5])),[1,.5,1,.5],atol=1e-9)
    def test_no_test_edges(self):
        self.assertNotIn('unseen', E.choose_cameras([{'edges':['a','b']}],1,'random',random.Random(1)))
if __name__=='__main__':unittest.main()
