"""Compare the first brake request on the same fixed sensor sequence."""
import argparse
import contextlib
import csv
import io
from pathlib import Path
import zipfile

from sketch_trace import replay


def inspect(path, views=None, writer=None):
    first = None
    mismatches = 0
    count = 0
    with contextlib.redirect_stdout(io.StringIO()):
        for row,guard,blocked in replay(path,views=views):
            count += 1
            if first is None and blocked:
                first = row['t']
            if views is not None:
                # Positions after the first differing decision do not
                # describe the path that a different controller would take.
                if blocked != row['blocked']:
                    break
                continue
            confirmed = sorted(guard.perception.vision.confirmed) if guard.perception.vision else []
            if (blocked != row['blocked'] or guard.state!=row['state'] or
                    guard.near_brake!=row['near'] or confirmed!=row['confirmed']):
                mismatches += 1
            if writer is None:
                continue
            for tr in row['tracks'] or [None]:
                fields = ['']*8
                if tr:
                    fields = [tr['id'],*tr['center'],tr['dt'],*tr['delta'],tr['kmh'],tr['motion']]
                writer.writerow([path.stem,row['frame'],row['t'],row['frame']-row['gnss'],
                                 row['frame']-row['imu'],*row['pos'],row['yaw'],row['speed']*3.6,
                                 *fields,'/'.join(row['confirmed']),row['state'],row['blocked'],row['near']])
    return first,mismatches,count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('traces',nargs='+',type=Path)
    parser.add_argument('--csv',type=Path,help='write a new frame and track table')
    args = parser.parse_args()
    for path in args.traces:
        if not zipfile.is_zipfile(path):
            parser.error(f'Not a completed trace: {path}. Wait until the run finishes.')
    with contextlib.ExitStack() as stack:
        writer = None
        if args.csv:
            writer = csv.writer(stack.enter_context(args.csv.open('x',encoding='utf-8-sig',newline='')))
            writer.writerow('trace frame seconds gnss_lag imu_lag ego_x ego_y yaw_rad ego_kmh '
                            'track center_x center_y dt dx dy kmh motion confirmed state brake near'.split())
        failures = 0
        print('trace frames mismatches first_brake_s(live_replay / front+right / lidar_only)')
        for path in args.traces:
            first,errors,count = inspect(path,writer=writer)
            failures += errors
            times = (first,inspect(path,(0,90))[0],inspect(path,())[0])
            print(path.stem,count,errors,' / '.join('-' if x is None else f'{x:.2f}' for x in times))
        if failures:
            raise SystemExit('Replay diverged from recorded decisions. Check code version and trace inputs.')


if __name__=='__main__':
    main()
