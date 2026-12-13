"""Read two independent USB sources. Keep byte archives and a record replay."""
import argparse
import json
from contextlib import ExitStack
from pathlib import Path
from queue import Queue, Empty
from threading import Thread, Event
import time
import signal
from stream import Decoder, encode, Record, DISCONNECT, STREAM_GAP, valid_id


def read_port(vid_pid, port, stop, *, identity=None, report=None):
    from usb_clock import probe
    from dataclasses import asdict
    import usb.core
    import usb.util
    vid,pid = (int(s,16) for s in vid_pid.split(':'))
    matches = [d for d in usb.core.find(find_all=True,idVendor=vid,idProduct=pid)
               if (d.bus,*(d.port_numbers or ())) == port]
    if len(matches)!=1:
        raise ConnectionError('expected one USB device at specified port')
    device = matches[0]
    try:
        endpoints = [ep for intf in device.get_active_configuration()
                     if intf.bInterfaceClass==255 for ep in intf
                     if ep.bEndpointAddress & 128 and ep.bmAttributes & 3 == 2]
        if len(endpoints)!=1 or endpoints[0].wMaxPacketSize!=512:
            raise ConnectionError('expected one high-speed vendor bulk IN')
        next_probe = 0
        while not stop.is_set():
            if report is not None and time.perf_counter_ns() >= next_probe:
                try:
                    report(dict(clock_probe=asdict(probe(device, identity))))
                except (usb.core.USBError, ValueError) as exc:
                    report(dict(clock_error=str(exc)))
                next_probe = time.perf_counter_ns() + 250_000_000
            yield bytes(endpoints[0].read(65536,timeout=2000))
    finally:
        usb.util.dispose_resources(device)


def collect(role, device, connect, raw, events, stop):
    retired = set()
    while not stop.is_set():
        decoder = Decoder()
        active = None
        def gap():
            events.put((role,Record(STREAM_GAP,0,device,active or 0,0,0,0,0,0,b'\0')))

        try:
            for chunk in connect():
                try:
                    raw.write(chunk)
                except OSError as exc:
                    raise RuntimeError('raw archive write failed') from exc
                for record in decoder.feed(chunk, report_loss=True):
                    if record is None:
                        gap()
                        continue
                    if record.device != device:
                        raise ValueError('unexpected AVIS identity')
                    if not record.epoch or record.epoch in retired:
                        gap()
                        decoder.stats['stale_epoch'] += 1
                        if decoder.stats['stale_epoch']==1:
                            events.put((role,'waiting for a fresh nonzero AVIS epoch'))
                        continue
                    if active is not None and active!=record.epoch:
                        retired.add(active)
                    active = record.epoch
                    events.put((role,record))
                if stop.is_set():
                    break
            if not stop.is_set():
                raise ConnectionError('stream ended')
        except (OSError,ValueError,ConnectionError) as exc:
            if active is not None:
                retired.add(active)
                events.put((role,Record(DISCONNECT,0,device,active,0,0,0,0,0,b'\0')))
            events.put((role,str(exc)))
        except Exception as exc:
            events.put((role,'fatal '+repr(exc)))
            stop.set()
        finally:
            if decoder.buf and not decoder.recovering:
                gap()
            events.put((role,dict(decoder.stats,trailing=len(decoder.buf),raw_end=raw.tell())))
        stop.wait(0.5)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('directory',type=Path)
    for name in ('overhead','hand'):
        p.add_argument('--'+name,nargs=3,required=True,metavar=('VID:PID','BUS.PORT.PATH','DEVICE'))
    p.add_argument('--clock-probe', choices=('overhead','hand','both'),
                   help='log EP0 times for compatible firmware only')
    args = p.parse_args()
    sources = [(role,v,tuple(map(int,port.split('.'))),int(device,0))
               for role,(v,port,device) in [('hand',args.hand),('overhead',args.overhead)]]
    if not all(valid_id(source[3]) for source in sources):
        p.error('AVIS device IDs must be nonzero uint32 values')
    if any(sources[0][i]==sources[1][i] for i in (2,3)):
        p.error('separate physical paths and AVIS identities required')
    stop = Event()
    signal.signal(signal.SIGINT,lambda *_:stop.set())
    events = Queue(maxsize=32)
    args.directory.mkdir(exist_ok=False)
    with ExitStack() as files:
        def create(name):
            return files.enter_context((args.directory/name).open('xb'))
        replay = create('merged.avis')
        log = create('events.jsonl')
        workers = [Thread(target=collect,args=(role,device,
                    lambda v=v,port=port,role=role,device=device: read_port(
                        v,port,stop,identity=device,report=(lambda data: events.put((role,data)))
                        if args.clock_probe in (role,'both') else None),create(role+'.raw'),events,stop),
                    daemon=True) for role,v,port,device in sources]
        for worker in workers:
            worker.start()
        fatal = False
        while any(w.is_alive() for w in workers) or not events.empty():
            try:
                role,event = events.get(timeout=.2)
            except Empty:
                continue
            except KeyboardInterrupt:
                stop.set()
                continue
            if hasattr(event,'payload'):
                replay.write(encode(event))
            else:
                report = json.dumps([time.monotonic_ns(),role,event])
                print(report,flush=True)
                log.write((report+'\n').encode())
                fatal |= isinstance(event,str) and event.startswith('fatal ')
        if fatal:
            raise SystemExit(1)


if __name__ == '__main__':
    main()
