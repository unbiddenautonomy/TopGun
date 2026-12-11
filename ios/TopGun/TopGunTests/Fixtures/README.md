# Gate -1 clips

The clip tests (`ObjectTrackerClipTests`, `HandPoseClipTests`) read recorded clips from this folder. The folder is
added to the test target as a folder reference, so everything under it is copied into the test bundle. With no clips,
the clip tests skip and the rest of the suite still runs. Gate -1 (blueprint 7.2, "Vision and performance checks")
needs the clips in place and every clip test passing on the test iPhone.

Clips are filmed with the iPhone. Tracker clips are scaled to 640 x 480 and re-compressed as JPEG at quality 12, to
imitate the drone camera. Hand clips are front-camera frames at 1280 x 720 or smaller. Keep each clip short (10 to
30 s), and check that nobody in a clip objects to it being stored in the repository; use Git LFS if the folder grows
past a few tens of megabytes.

## Tracker clips: `tracker/<name>/`

One folder per clip, holding the JPEG frames and a `clip.json`:

```json
{
  "fps": 20,
  "kind": "person",
  "occlusion": false,
  "select": [0.52, 0.48],
  "frames": [
    { "file": "0001.jpg", "visible": true, "box": [0.41, 0.22, 0.18, 0.55] },
    { "file": "0002.jpg", "visible": true }
  ]
}
```

| Field | Meaning |
| --- | --- |
| `fps` | Frame rate of the clip. Frames are fed to the tracker at this rate, because loss is timed on the phone clock. |
| `kind` | `person` or `object`, the target the pilot means |
| `occlusion` | `true` for the occlusion clips of check 2: the target is fully hidden from the first frame with `visible` false |
| `select` | Tap point, normalised, origin top-left, y down. Or `selectBox`: `[x, y, width, height]`, as a drag. |
| `frames[].visible` | The target is in view on this frame |
| `frames[].box` | Optional hand label, `[x, y, width, height]` normalised. Person clips use its height for the 10 % re-seed check. |

Needed for Gate -1: 5 clips of a walking person and 3 of an object (`occlusion` false), and 3 clips with a full
occlusion (`occlusion` true).

## Hand clips: `hands/<name>/`

```json
{
  "fps": 30,
  "distanceM": 0.5,
  "activity": false,
  "events": [ { "class": "fist", "startMs": 1200, "endMs": 2600 } ],
  "frames": ["0001.jpg", "0002.jpg"]
}
```

| Field | Meaning |
| --- | --- |
| `fps` | Frame `i` is stamped `i * 1000 / fps` ms. Classification and debouncing run on these stamps, not in real time. |
| `distanceM` | 0.5 or 1.0, for the record |
| `activity` | `true` for the false-positive clip of check 5: ordinary activity with a second person in view, no gesture meant |
| `events` | Each attempt at a gesture: `class` is one of `openPalm`, `fist`, `pointUp`, `pointDown`, `thumbLeft`, `thumbRight`, `victory`; `startMs` is when the hand reaches the pose, `endMs` when it leaves it |

Needed for Gate -1: each class performed 20 times at 0.5 m and 20 times at 1.0 m, and one 10 minute activity clip.

## Running

```sh
xcodebuild test -project ios/TopGun/TopGun.xcodeproj -scheme TopGun \
  -destination 'platform=iOS,name=<the test iPhone>'
```

The decode-time and Vision-time checks assert only on a real iPhone; the simulator skips them.
