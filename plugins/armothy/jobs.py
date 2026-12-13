"""Cross-process durable job ledger shared by the MCP adapter and Fusion."""
import hashlib, json, re, sqlite3, time
from pathlib import Path

TERMINAL = {
    'applied_verified',
    'applied_verification_failed',
    'failed_before_mutation',
    'interrupted_state_unknown',
    'cancelled',
    'saved_reopened',
    'exported_verified',
    'completed',
}
TERMINAL_TUPLE = tuple(sorted(TERMINAL))
SPILL_THRESHOLD = 131072  # 128 KB
SUMMARY_FIELDS = (
    'sample_count',
    'source',
    'scope',
    'units',
    'restored',
    'continuous_collision_proof',
    'physical_travel_qualified',
    'sha256',
    'path',
    'state',
    'matches_expected',
)


def digest(v):
    return hashlib.sha256(
        json.dumps(v, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    ).hexdigest()


def _spill_payload(job, limit=SPILL_THRESHOLD):
    """Spill oversized job records (> limit bytes) to disk, returning a compact summary."""
    raw = json.dumps(job, allow_nan=False).encode()
    if len(raw) <= limit:
        return job, raw
    from policy import diagnostic_path

    identifier = job.get('operation_id', 'unknown')
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', identifier):
        raise ValueError('Invalid stored operation ID')
    checksum = hashlib.sha256(raw).hexdigest()
    path = diagnostic_path('job-results/' + identifier + '-' + checksum[:16] + '.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        path.write_bytes(raw)
    elif hashlib.sha256(path.read_bytes()).hexdigest() != checksum:
        raise RuntimeError('Retained native job record changed')
    summary = {k: v for k, v in job.items() if k not in ('result', 'partial_result')}
    for field in ('result', 'partial_result'):
        if field not in job:
            continue
        value = job[field]
        kept = (
            {k: value[k] for k in SUMMARY_FIELDS if k in value}
            if isinstance(value, dict)
            else {}
        )
        summary[field] = dict(
            kept,
            native_result_path=str(path),
            native_result_sha256=checksum,
            native_result_field=field,
            transport_note='Full exact native record retained on disk; this bounded response does not omit evidence.',
        )
    return summary, json.dumps(summary, allow_nan=False).encode()


class Jobs:
    def __init__(self, path):
        from policy import within_repo

        self.path = within_repo(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.connect() as c:
            c.execute(
                'CREATE TABLE IF NOT EXISTS jobs ('
                'id TEXT PRIMARY KEY, '
                'data TEXT NOT NULL, '
                'status TEXT, '
                'updated_at REAL)'
            )
            cols = {row[1] for row in c.execute('PRAGMA table_info(jobs)').fetchall()}
            if 'status' not in cols:
                c.execute('ALTER TABLE jobs ADD COLUMN status TEXT')
            if 'updated_at' not in cols:
                c.execute('ALTER TABLE jobs ADD COLUMN updated_at REAL')
            c.execute('CREATE INDEX IF NOT EXISTS idx_jobs_status ON jobs(status)')
            c.execute('CREATE INDEX IF NOT EXISTS idx_jobs_updated_at ON jobs(updated_at)')
            # Backfill indexed columns once for any legacy rows missing them.
            missing = c.execute(
                'SELECT id, data FROM jobs WHERE status IS NULL OR updated_at IS NULL'
            ).fetchall()
            for key, raw in missing:
                try:
                    j = json.loads(raw)
                except Exception:
                    j = {}
                c.execute(
                    'UPDATE jobs SET status=?, updated_at=? WHERE id=?',
                    (j.get('status', 'unknown'), float(j.get('updated_at', j.get('created_at', 0.0))), key),
                )

    def connect(self):
        c = sqlite3.connect(str(self.path), timeout=10)
        c.execute('PRAGMA journal_mode=WAL')
        return c

    def get(self, key):
        with self.connect() as c:
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
        if row is None:
            raise ValueError('Unknown operation_id')
        return json.loads(row[0])

    def public(self, key, limit=524288):
        """Bound tool transport while retaining the exact durable native record."""
        with self.connect() as c:
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
        if row is None:
            raise ValueError('Unknown operation_id')
        raw = row[0].encode()
        job = json.loads(raw)
        if len(raw) <= limit:
            return job
        summary, _ = _spill_payload(job, limit=limit)
        return summary

    def has_active_running(self):
        """O(1) indexed check for any non-terminal, non-queued job."""
        placeholders = ','.join('?' for _ in TERMINAL_TUPLE)
        with self.connect() as c:
            row = c.execute(
                f"SELECT 1 FROM jobs WHERE status NOT IN ({placeholders}) AND status != 'queued' LIMIT 1",
                TERMINAL_TUPLE,
            ).fetchone()
        return row is not None

    def submit(self, key, kind, args):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', key):
            raise ValueError('Invalid operation_id')
        h = digest({'tool': kind, 'arguments': args})
        placeholders = ','.join('?' for _ in TERMINAL_TUPLE)
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
            if row:
                j = json.loads(row[0])
                if j['request_hash'] != h:
                    raise ValueError('OPERATION_ID_CONFLICT: existing ID has a different payload')
                return j, False
            pending = c.execute(
                f'SELECT id FROM jobs WHERE status NOT IN ({placeholders}) LIMIT 1',
                TERMINAL_TUPLE,
            ).fetchone()
            if pending:
                raise ValueError('WRITER_BUSY: finish or cancel ' + pending[0])
            now = time.time()
            j = {
                'operation_id': key,
                'tool': kind,
                'request_hash': h,
                'status': 'queued',
                'created_at': now,
                'updated_at': now,
            }
            c.execute(
                'INSERT INTO jobs (id, data, status, updated_at) VALUES (?, ?, ?, ?)',
                (key, json.dumps(j), 'queued', now),
            )
            self._prune_in_tx(c, keep_terminal=100, max_age_days=14)
            return j, True

    def update(self, key, **fields):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
            if not row:
                raise ValueError('Unknown operation_id')
            j = json.loads(row[0])
            now = time.time()
            j.update(fields, updated_at=now)
            compact, raw = _spill_payload(j, limit=SPILL_THRESHOLD)
            c.execute(
                'UPDATE jobs SET data=?, status=?, updated_at=? WHERE id=?',
                (raw.decode(), compact['status'], now, key),
            )
            return compact

    def start(self, key, boot_id):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
            if not row:
                raise ValueError('Unknown operation_id')
            j = json.loads(row[0])
            if j['status'] != 'queued':
                return False
            now = time.time()
            j.update(status='running', boot_id=boot_id, updated_at=now)
            c.execute(
                'UPDATE jobs SET data=?, status=?, updated_at=? WHERE id=?',
                (json.dumps(j), 'running', now, key),
            )
            return True

    def cancel(self, key):
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            row = c.execute('SELECT data FROM jobs WHERE id=?', (key,)).fetchone()
            if not row:
                raise ValueError('Unknown operation_id')
            j = json.loads(row[0])
            if j['status'] != 'queued':
                return dict(j, cancellation_refused='Running native operations cannot be interrupted safely.')
            now = time.time()
            j.update(status='cancelled', updated_at=now)
            c.execute(
                'UPDATE jobs SET data=?, status=?, updated_at=? WHERE id=?',
                (json.dumps(j), 'cancelled', now, key),
            )
            return j

    def recover(self, boot_id):
        placeholders = ','.join('?' for _ in TERMINAL_TUPLE)
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            rows = c.execute(
                f"SELECT id, data FROM jobs WHERE status NOT IN ({placeholders}) AND status != 'queued'",
                TERMINAL_TUPLE,
            ).fetchall()
            for key, data in rows:
                j = json.loads(data)
                if j.get('boot_id') != boot_id:
                    now = time.time()
                    j.update(
                        status='interrupted_state_unknown',
                        updated_at=now,
                        error='Fusion runtime restarted; inspect state before recovery. This operation will not replay.',
                    )
                    c.execute(
                        'UPDATE jobs SET data=?, status=?, updated_at=? WHERE id=?',
                        (json.dumps(j), 'interrupted_state_unknown', now, key),
                    )

    def _prune_in_tx(self, c, keep_terminal=100, max_age_days=14):
        cutoff = time.time() - max_age_days * 86400.0
        removed = 0
        # 1. Remove dead legacy J2 rows.
        cur = c.execute("DELETE FROM jobs WHERE id LIKE 'fusion_discard_failed_j2_%'")
        removed += cur.rowcount
        # 2. Remove stale failed/interrupted terminal rows older than cutoff.
        cur = c.execute(
            "DELETE FROM jobs WHERE status IN ('applied_verification_failed', 'interrupted_state_unknown') AND updated_at < ?",
            (cutoff,),
        )
        removed += cur.rowcount
        # 3. Remove any terminal rows older than cutoff.
        placeholders = ','.join('?' for _ in TERMINAL_TUPLE)
        cur = c.execute(
            f'DELETE FROM jobs WHERE status IN ({placeholders}) AND updated_at < ?',
            (*TERMINAL_TUPLE, cutoff),
        )
        removed += cur.rowcount
        # 4. Cap remaining terminal rows to keep_terminal most recent.
        if keep_terminal >= 0:
            cur = c.execute(
                f'DELETE FROM jobs WHERE status IN ({placeholders}) AND id NOT IN ('
                f'SELECT id FROM jobs WHERE status IN ({placeholders}) ORDER BY updated_at DESC LIMIT ?)',
                (*TERMINAL_TUPLE, *TERMINAL_TUPLE, keep_terminal),
            )
            removed += cur.rowcount
        return removed

    def prune(self, keep_terminal=100, max_age_days=14, vacuum=False, spill_existing=False):
        """Prune old/legacy terminal rows, optionally spill existing bloated rows and VACUUM."""
        spilled = 0
        with self.connect() as c:
            c.execute('BEGIN IMMEDIATE')
            removed = self._prune_in_tx(c, keep_terminal=keep_terminal, max_age_days=max_age_days)
            if spill_existing:
                large_rows = c.execute(
                    'SELECT id, data FROM jobs WHERE length(data) > ?', (SPILL_THRESHOLD,)
                ).fetchall()
                for key, raw in large_rows:
                    try:
                        j = json.loads(raw)
                        compact, compact_raw = _spill_payload(j, limit=SPILL_THRESHOLD)
                        c.execute(
                            'UPDATE jobs SET data=?, status=?, updated_at=? WHERE id=?',
                            (
                                compact_raw.decode(),
                                compact.get('status', 'unknown'),
                                float(compact.get('updated_at', compact.get('created_at', 0.0))),
                                key,
                            ),
                        )
                        spilled += 1
                    except Exception:
                        continue
        if vacuum:
            conn = sqlite3.connect(str(self.path), timeout=30, isolation_level=None)
            try:
                conn.execute('PRAGMA wal_checkpoint(TRUNCATE)')
                conn.execute('VACUUM')
                conn.execute('PRAGMA wal_checkpoint(TRUNCATE)')
            finally:
                conn.close()
        return {'removed': removed, 'spilled': spilled, 'vacuumed': vacuum}
