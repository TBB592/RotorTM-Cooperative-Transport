import unittest
from speed_experiments import screening
class ScreeningTests(unittest.TestCase):
    def test_clock_error_cannot_pass(self):
        r={'异常':'clock reversed','是否完成预定观察':True,'原版模型未修改':True,'记录质量':{'记录完整性通过':True}}
        self.assertFalse(screening(r,{}, {'请求峰值速度_米每秒':1,'参考峰值速度_米每秒':1})['允许继续更高速'])
    def test_reduced_reference_is_not_requested_speed_validation(self):
        r={'异常':None,'是否完成预定观察':True,'原版模型未修改':True,'记录质量':{'记录完整性通过':True}}
        s=screening(r,{}, {'请求峰值速度_米每秒':10,'参考峰值速度_米每秒':2.8})
        self.assertFalse(s['允许继续更高速'])
        self.assertIn('参考速度',s['原因'])
if __name__=='__main__':unittest.main()
