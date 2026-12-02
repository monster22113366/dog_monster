"""Decode an archived experiment using its own schema and capture watermark."""
import argparse
from contextlib import ExitStack
import csv
import json
from pathlib import Path
import zipfile

from protocol import MASK, INVALID_TIME
from session import Session


def save_json(path, data):
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def _export(directory):
    directory = Path(directory)
    meta = json.loads((directory/'metadata.json').read_text())
    schema = json.loads((directory/'schema.json').read_text())
    session = Session(schema, meta)
    groups = {g['id']: g for g in schema['groups']}
    data = directory/'data'
    data.mkdir(exist_ok=True)
    stats, systems, ctrl = {}, [], {}
    exec_total = exec_samples = overrun_samples = 0
    with ExitStack() as stack:
        writers = {}
        for gid, (cols, _) in session.formats.items():
            csvfile = stack.enter_context((data/(session.names[gid]+'.csv')).open('w', newline=''))
            writers[gid] = csv.writer(csvfile)
            writers[gid].writerow(['timestamp_us','sequence', *cols])
            stats[gid] = dict(frames=0, timestamped_frames=0, first_us=None, last_us=None, gaps=None,
                              first_timed_row=None, last_timed_row=None)
        raw = stack.enter_context((directory/'raw.bin').open('rb'))
        while True:
            block = raw.read(65536)
            for frame in session.feed(block, final=not block):
                gid, seq, stamp, values, _, delta = frame
                writers[gid].writerow([stamp, seq, *values.values()])
                st = stats[gid]
                st['frames'] += 1
                if delta is not None:
                    st['gaps'] = (st['gaps'] or 0) + delta - 1
                if stamp != INVALID_TIME:
                    st['timestamped_frames'] += 1
                    st['last_timed_row'] = st['frames']
                    if st['first_us'] is None:
                        st['first_timed_row'] = st['frames']
                        st['first_us'] = stamp
                    st['last_us'] = stamp
                if gid == 0:
                    if len(systems) == 2:
                        systems.pop()
                    systems.append(values)
                if groups[gid]['name'] == 'ctrl' and stamp != INVALID_TIME:
                    if 'exec_us' in values:
                        ctrl['observed_max_us'] = max(ctrl.get('observed_max_us',0), values['exec_us'])
                        exec_total += values['exec_us']
                        exec_samples += 1
                    if 'exec_max_us' in values:
                        ctrl['firmware_lifetime_max_us'] = values['exec_max_us']
                    if 'overrun_count' in values:
                        overrun_samples += 1
                        ctrl.setdefault('first_overrun_count',values['overrun_count'])
                        ctrl['last_overrun_count'] = values['overrun_count']
            if not block:
                break
    limits = [t for st in stats.values() for t in (st['first_us'],st['last_us']) if t is not None]
    counts = {**session.errors, **session.counts}
    text = ['# Telemetry capture', '', f"Experiment: {meta['name']}. End: {meta.get('end_reason')}.",
            f"Identity: {session.identity}. Valid raw start offset: {session.start}.",
            f"MCU time range (µs): {min(limits) if limits else 'unknown'} … {max(limits) if limits else 'unknown'}.",
            '', '| Group | Frames | Configured Hz | Received Hz in timed span | Timestamped rows Hz | Interior missing sequences | Queue drops Δ | RTT drops Δ |',
            '|---|---:|---:|---:|---:|---:|---:|---:|']
    for gid, st in stats.items():
        span = (st['last_us'] or 0) - (st['first_us'] or 0)
        # Exclude the untimed edges; interior received rows still lie within the observed interval.
        rows = st['last_timed_row'] - st['first_timed_row'] if span > 0 else 0
        st['observed_hz'] = rows * 1e6 / span if span > 0 else None
        st['timestamped_hz'] = (st['timestamped_frames']-1) * 1e6 / span if span > 0 else None
        for field in ('queue_drop','rtt_drop'):
            key = field+'.'+session.names[gid]
            st[field+'_delta'] = ((systems[-1][key]-systems[0][key]) & MASK
                                  if len(systems)==2 and key in systems[0] else None)
        def display(value):
            return 'unknown' if value is None else str(round(value, 3))
        text.append('| '+' | '.join([session.names[gid],str(st['frames']),str(groups[gid]['hz']),display(st['observed_hz']),
            display(st['timestamped_hz']),display(st['gaps']),display(st['queue_drop_delta']),display(st['rtt_drop_delta'])])+' |')
    if exec_samples:
        ctrl['observed_samples'] = exec_samples
        ctrl['observed_mean_us'] = exec_total / exec_samples
    if overrun_samples >= 2:
        if ctrl['last_overrun_count'] < MASK:
            ctrl['observed_overrun_delta'] = ctrl['last_overrun_count'] - ctrl['first_overrun_count']
    health = {}
    if systems:
        latest = systems[-1]
        health = {name:latest[name] for name in ('dwt_status','clock_hz','isr_pending','main_pending','up_free','encode_drop')
                  if name in latest}
        health['sample_peak_cycles'] = ({name:latest['sample_max_cycles.'+name] for name in session.names.values()
                                         if 'sample_max_cycles.'+name in latest}
                                        if latest['dwt_status'] == 1 else None)
    text += ['', f"Latest System health: {json.dumps(health) if health else 'unknown'}.",
             f"CRC failures: {counts.get('crc',0)}. Header/layout errors: "
             f"{counts.get('invalid_header',0)}/{counts.get('layout',0)}.",
             f"Decoder and timestamp counters: {json.dumps(counts)}.",
             'Observed Hz counts arrivals between the first and last valid MCU timestamps, including interior '
             'untimed arrivals. Edge rows are excluded. Per-group timestamped_hz counts only timed rows.',
             'Control mean/max summarize sampled exec_us. Lifetime max is the last reported firmware high-water '
             'mark. Overrun delta spans the first and last usable unsaturated counter reports; missing delta is unknown.',
             f"Control statistics: {json.dumps(ctrl) if ctrl else 'unknown'}.",
             f"Session anomaly: {session.problem or 'none observed'}. Capture error: {meta.get('error') or 'none reported'}.",
             '', 'Missing first/last frames are unknown. Queue/RTT deltas cover only the interval between '
             'accepted System reports. Interior gaps can include those drops; do not add these counts. '
             'Groups have independent time axes. No interpolation. UINT64_MAX denotes unavailable MCU time.']
    (directory/'summary.md').write_text('\n'.join(text)+'\n')
    meta.update(analysis_status="complete", analysis_error=None, identity=session.identity, mcu_identity=session.reported, valid_start_offset=session.start,
                session_problem=session.problem, quality=counts, ctrl=ctrl, system_health=health,
                groups_observed={session.names[i]:v for i,v in stats.items()})
    save_json(directory/'metadata.json',meta)
    archive = directory.parent/(directory.name+'.zip')
    tmp = archive.with_suffix('.zip.tmp')
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        for name in ('raw.bin','schema.json','metadata.json','summary.md','openocd.log'):
            z.write(directory/name, directory.name+'/'+name)
        for gid in stats:
            path = data/(session.names[gid]+'.csv')
            z.write(path, directory.name+'/data/'+path.name)
    tmp.replace(archive)
    return archive


def analyze(directory):
    directory = Path(directory)
    try:
        return _export(directory)
    except Exception as exc:
        # Preserve capture outcome and raw bytes even if validation, CSV or ZIP fails.
        path = directory/'metadata.json'
        try:
            meta = json.loads(path.read_text())
            meta.update(analysis_status='failed', analysis_error=str(exc))
            save_json(path,meta)
        except (OSError, ValueError):
            pass
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    print(analyze(parser.parse_args().directory))
