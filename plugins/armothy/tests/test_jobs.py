import concurrent.futures,tempfile,unittest,json,hashlib
from pathlib import Path
from jobs import Jobs
from policy import configure_environment
configure_environment()
class LedgerTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.path=Path(self.tmp.name)/'jobs.db';self.jobs=Jobs(self.path)
    def tearDown(self):self.tmp.cleanup()
    def test_concurrent_duplicate_delivered_once(self):
        def submit(_):return Jobs(self.path).submit('same','edit',{'x':1})[1]
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:self.assertEqual(sum(ex.map(submit,range(16))),1)
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:self.assertEqual(sum(ex.map(lambda _:Jobs(self.path).start('same','fusion-a'),range(16))),1)
    def test_conflicting_retry_rejected(self):
        self.jobs.submit('a','edit',{'x':1})
        with self.assertRaisesRegex(ValueError,'CONFLICT'):self.jobs.submit('a','edit',{'x':2})
    def test_one_writer(self):
        self.jobs.submit('a','edit',{})
        with self.assertRaisesRegex(ValueError,'WRITER_BUSY'):self.jobs.submit('b','edit',{})
    def test_cancelled_queue_cannot_execute(self):
        self.jobs.submit('a','edit',{});self.assertEqual(self.jobs.cancel('a')['status'],'cancelled');self.assertFalse(self.jobs.start('a','boot'))
    def test_running_cannot_cancel(self):
        self.jobs.submit('a','edit',{});self.jobs.start('a','boot');self.assertIn('cancellation_refused',self.jobs.cancel('a'));self.assertEqual(self.jobs.get('a')['status'],'running')
    def test_restart_does_not_replay_uncertain_mutation(self):
        self.jobs.submit('a','edit',{});self.jobs.start('a','old');fresh=Jobs(self.path);fresh.recover('new')
        self.assertEqual(fresh.get('a')['status'],'interrupted_state_unknown');self.assertFalse(fresh.start('a','new'))
    def test_completed_result_survives_restart(self):
        self.jobs.submit('a','edit',{});self.jobs.start('a','old');self.jobs.update('a',status='applied_verified',result={'n':42})
        fresh=Jobs(self.path);fresh.recover('new');self.assertEqual(fresh.get('a')['result'],{'n':42});self.assertFalse(fresh.submit('a','edit',{})[1])
    def test_id_cannot_be_path(self):
        with self.assertRaises(ValueError):self.jobs.submit('../bad','edit',{})
    def test_large_result_recovery_is_bounded_and_preserves_exact_native_record(self):
        self.jobs.submit('large-fixture','motion',{})
        self.jobs.start('large-fixture','fixture')
        original=self.jobs.update('large-fixture',status='completed',result={'sample_count':2,'samples':[{'value':1},{'value':2}]})
        public=self.jobs.public('large-fixture',limit=1)
        self.assertNotIn('samples',public['result'])
        raw=Path(public['result']['native_result_path']).read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),public['result']['native_result_sha256'])
        self.assertEqual(json.loads(raw),original)
        self.assertEqual(self.jobs.get('large-fixture'),original)
        self.assertEqual(public['status'],'completed')
if __name__=='__main__':unittest.main(verbosity=2)
