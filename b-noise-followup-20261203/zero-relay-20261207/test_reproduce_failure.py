"""Regression: a retained setup failure must not be masked by missing parameters."""
import contextlib,importlib.util,io,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
spec=importlib.util.spec_from_file_location('reproduce',Path(__file__).resolve().parents[1]/'baseline-repair/reproduce.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
class SetupFailureTest(unittest.TestCase):
 def test_no_snapshot_after_setup_failure(self):
  with tempfile.TemporaryDirectory() as temp:
   base=Path(temp);output=base/'output';paths={'REPAIR_BUNDLE':base/'bundle','KIT_DIR':base/'kit','OUTPUT_ROOT':output}
   def fake_run(*args,**kwargs):
    if '/tools/experiment.py' in args:
     (output/'experiments/setup-failure-summary.json').write_text(json.dumps({'reason':'setup_error'}))
   def capture(*args):return 'kit-sha' if args[0]=='git' else 'image-id'
   with patch.object(module,'META',{'kit_sha':'kit-sha','image_id':'image-id','private_inputs_sha256':{}}),patch.object(module,'needed',side_effect=lambda k:paths[k]),patch.object(module,'capture',side_effect=capture),patch.object(module,'inspect',return_value=None),patch.object(module,'run',side_effect=fake_run),patch('sys.argv',['reproduce.py','setup-failure']),patch.dict('os.environ',{'REPAIR_CONTAINER':'adp-baseline-repair-public-regression'}),contextlib.redirect_stdout(io.StringIO()) as stdout:
    with self.assertRaises(SystemExit) as error:module.main()
   self.assertEqual(error.exception.code,2)
   self.assertEqual(json.loads(stdout.getvalue())['result'],'setup_error')
   self.assertTrue((output/'experiments/setup-failure-summary.json').is_file())
   self.assertFalse((output/'experiments/setup-failure-monitor/parameters.json').exists())
if __name__=='__main__':unittest.main()