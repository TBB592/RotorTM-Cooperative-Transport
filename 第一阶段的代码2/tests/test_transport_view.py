import unittest
from transport_view import follow_actual_payload
class ViewTests(unittest.TestCase):
    def test_follow_camera_preserves_original_view_and_world(self):
        original={'Visualization Manager':{'Global Options':{'Fixed Frame':'simulator'},'Views':{'Current':{'Target Frame':'<Fixed Frame>','Focal Point':{'X':1,'Y':2,'Z':3},'Distance':4}}}}
        result=follow_actual_payload(original)
        self.assertEqual(original['Visualization Manager']['Views']['Current']['Target Frame'],'<Fixed Frame>')
        self.assertEqual(result['Visualization Manager']['Global Options']['Fixed Frame'],'simulator')
        view=result['Visualization Manager']['Views']['Current']
        self.assertEqual(view['Target Frame'],'transport_camera')
        self.assertEqual(view['Focal Point'],{'X':0.,'Y':0.,'Z':0.})
        self.assertGreaterEqual(view['Distance'],6.)
if __name__=='__main__':unittest.main()
