"""
review_run.py
Play back recorded frames from a run in slow motion, with the commanded
rates/thrust for that frame overlaid (from commands.csv) when available.
"""

import cv2
import glob
import os
import csv
import argparse


def load_commands(log_dir):
    """commands.csv has no frame_id, only timestamp -- build a sorted list
    of (timestamp, roll, pitch, yaw, thrust, source) so we can find the
    command whose timestamp is closest to each frame's timestamp."""
    path = os.path.join(log_dir, "commands.csv")
    rows = []
    if not os.path.exists(path):
        return rows
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        for row in reader:
            try:
                t = float(row[0])
                roll, pitch, yaw, thrust = (float(row[2]), float(row[3]),
                                             float(row[4]), float(row[5]))
                source = row[6] if len(row) > 6 else ""
                rows.append((t, roll, pitch, yaw, thrust, source))
            except (ValueError, IndexError):
                continue
    rows.sort(key=lambda r: r[0])
    return rows


def nearest_command(commands, t, last_idx):
    """Linear scan forward from last_idx since both streams are time-sorted
    -- avoids re-scanning the whole list every frame."""
    if not commands:
        return None, last_idx
    idx = last_idx
    while idx + 1 < len(commands) and commands[idx + 1][0] <= t:
        idx += 1
    return commands[idx], idx


def play_run(log_dir, start_frame=0):
    img_dir = os.path.join(log_dir, "images")
    frame_files = sorted(glob.glob(os.path.join(img_dir, "*.jpg")))
    if not frame_files:
        # fall back in case RECORD_IMAGE_FORMAT was changed from jpg
        frame_files = sorted(glob.glob(os.path.join(img_dir, "*.*")))
    if not frame_files:
        print(f"No frames found in {img_dir}")
        print("(expected files like 000001_<timestamp>.jpg -- check the run folder)")
        return

    commands = load_commands(log_dir)
    cmd_idx = 0

    print(f"Playing {len(frame_files)} frames from {img_dir}...")
    print("Controls: 'q' quit, space pause/resume, any other key = advance one frame while paused")

    paused = False
    if start_frame > 0:
        print(f"Skipping to frame {start_frame}...")
    for fpath in frame_files:
        img = cv2.imread(fpath)
        if img is None:
            continue

        fname = os.path.basename(fpath)
        try:
            frame_id_str, ts_str = fname.rsplit(".", 1)[0].split("_", 1)
            frame_ts = float(ts_str)
        except ValueError:
            frame_id_str, frame_ts = fname, None

        try:
            frame_id_num = int(frame_id_str)
        except ValueError:
            frame_id_num = None

        # Fast-forward silently past frames before the requested start
        # point -- no window shown, no key wait, so this is instant
        # regardless of how far into the run start_frame is.
        if frame_id_num is not None and frame_id_num < start_frame:
            if frame_ts is not None and commands:
                _, cmd_idx = nearest_command(commands, frame_ts, cmd_idx)
            continue
        elif frame_id_num is None and start_frame > 0:
            # Can't parse a numeric frame id to compare against start_frame;
            # fall back to treating every frame as reachable rather than
            # silently skipping the whole run.
            pass
        elif frame_id_num is not None and frame_id_num >= start_frame and start_frame > 0:
            paused = True  # land paused exactly on the requested frame
            start_frame = 0  # only pause once, on arrival

        overlay = img.copy()
        cv2.putText(overlay, f"frame {frame_id_str}", (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if frame_ts is not None and commands:
            cmd, cmd_idx = nearest_command(commands, frame_ts, cmd_idx)
            if cmd is not None:
                _, roll, pitch, yaw, thrust, source = cmd
                cv2.putText(overlay,
                            f"rates=[{roll:+.2f} {pitch:+.2f} {yaw:+.2f}] thrust={thrust:.2f} [{source}]",
                            (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        cv2.imshow("Run Playback (slow motion)", overlay)

        while True:
            key = cv2.waitKey(0 if paused else 30) & 0xFF
            if key == ord('q'):
                cv2.destroyAllWindows()
                return
            if key == ord(' '):
                paused = not paused
                continue
            break  # any other key while paused advances one frame; normal wait falls through here too

    cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=str, default=None,
                         help="Full path to run folder, e.g. logs/run_20260719_071850")
    parser.add_argument("--start-frame", type=int, default=0,
                         help="Frame number to jump to and start paused on, e.g. --start-frame 000104 or --start-frame 104")
    args = parser.parse_args()

    if args.run:
        play_run(args.run, start_frame=args.start_frame)
    else:
        runs = sorted(glob.glob("logs/run_*"), reverse=True)
        if not runs:
            print("No runs found under logs/")
        else:
            print("Recent runs:")
            for i, r in enumerate(runs[:5]):
                print(f"  {i}: {r}")
            idx = int(input("Enter number to play: "))
            play_run(runs[idx], start_frame=args.start_frame)