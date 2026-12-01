"""Cross-process durable job ledger shared by the MCP adapter and Fusion."""
import hashlib,json,re,sqlite3,time
from pathlib import Path
TERMINAL={'applied_verified','applied_verification_failed','failed_before_mutation','interrupted_state_unknown','cancelled','saved_reopened','exported_verified','completed'}
def digest(v): return hashlib.sha256(json.dumps(v,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
class Jobs:
    def __init__(self,path):
        from policy import within_repo
        self.path=within_repo(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        with self.connect() as c:
            c.execute('CREATE TABLE IF NOT EXISTS jobs (id TEXT PRIMARY KEY, data TEXT NOT NULL)')
    def connect(self):
        c=sqlite3.connect(str(self.path),timeout=10);c.execute('PRAGMA journal_mode=WAL');return c
    def get(self,key):
        with self.connect() as c:
            row=c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()
        if row is None: raise ValueError('Unknown operation_id')
        return json.loads(row[0])
    def public(self,key,limit=524288):
        """Bound tool transport while retaining the exact durable native record."""
        from policy import diagnostic_path
        with self.connect() as c:row=c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()
        if row is None:raise ValueError('Unknown operation_id')
        raw=row[0].encode();job=json.loads(raw)
        if len(raw)<=limit:return job
        identifier=job['operation_id']
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',identifier):raise ValueError('Invalid stored operation ID')
        checksum=hashlib.sha256(raw).hexdigest()
        path=diagnostic_path('job-results/'+identifier+'-'+checksum[:16]+'.json');path.parent.mkdir(exist_ok=True)
        if not path.exists():path.write_bytes(raw)
        elif hashlib.sha256(path.read_bytes()).hexdigest()!=checksum:raise RuntimeError('Retained native job record changed')
        summary={k:v for k,v in job.items() if k not in ('result','partial_result')}
        for field in ('result','partial_result'):
            if field not in job:continue
            value=job[field]
            kept={k:value[k] for k in ('sample_count','source','scope','units','restored','continuous_collision_proof','physical_travel_qualified') if isinstance(value,dict) and k in value}
            summary[field]=dict(kept,native_result_path=str(path),native_result_sha256=checksum,
                native_result_field=field,transport_note='Full exact native record retained on disk; this bounded response does not omit evidence.')
        return summary
    def submit(self,key,kind,args):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',key):raise ValueError('Invalid operation_id')
        h=digest({'tool':kind,'arguments':args})
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            row=c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()
            if row:
                j=json.loads(row[0])
                if j['request_hash']!=h:raise ValueError('OPERATION_ID_CONFLICT: existing ID has a different payload')
                return j,False
            pending=[json.loads(r[0]) for r in c.execute('SELECT data FROM jobs') if json.loads(r[0])['status'] not in TERMINAL]
            if pending:raise ValueError('WRITER_BUSY: finish or cancel '+pending[0]['operation_id'])
            j={'operation_id':key,'tool':kind,'request_hash':h,'status':'queued','created_at':time.time(),'updated_at':time.time()}
            c.execute('INSERT INTO jobs VALUES (?,?)',(key,json.dumps(j)));return j,True
    def update(self,key,**fields):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE');row=c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()
            if not row:raise ValueError('Unknown operation_id')
            j=json.loads(row[0]);j.update(fields,updated_at=time.time())
            c.execute('UPDATE jobs SET data=? WHERE id=?',(json.dumps(j,allow_nan=False),key));return j
    def start(self,key,boot_id):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE');j=json.loads(c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()[0])
            if j['status']!='queued':return False
            j.update(status='running',boot_id=boot_id,updated_at=time.time())
            c.execute('UPDATE jobs SET data=? WHERE id=?',(json.dumps(j),key));return True
    def cancel(self,key):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE');row=c.execute('SELECT data FROM jobs WHERE id=?',(key,)).fetchone()
            if not row:raise ValueError('Unknown operation_id')
            j=json.loads(row[0])
            if j['status']!='queued':return dict(j,cancellation_refused='Running native operations cannot be interrupted safely.')
            j.update(status='cancelled',updated_at=time.time());c.execute('UPDATE jobs SET data=? WHERE id=?',(json.dumps(j),key));return j
    def recover(self,boot_id):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            for key,data in c.execute('SELECT id,data FROM jobs').fetchall():
                j=json.loads(data)
                if j['status'] not in TERMINAL and j['status']!='queued' and j.get('boot_id')!=boot_id:
                    j.update(status='interrupted_state_unknown',error='Fusion runtime restarted; inspect state before recovery. This operation will not replay.')
                    c.execute('UPDATE jobs SET data=? WHERE id=?',(json.dumps(j),key))
