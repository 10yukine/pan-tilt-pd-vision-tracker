# Pan-tilt tracker audit plan, December 2026

Audited at `c258a3c` on `main` (2026-12-16). **Approved so far: this plan on its own branch. Nothing else.** PRs, merges, installs and flashing the board need Joshua's yes.

The controller is clean and its 5 tests pass. Nothing was tried on the real rig.

| # | Item | Win | Risk | Status |
|---|---|---|---|---|
| 1 | Test the serial bridge | Protects the guard against bad servo angles | Low | Not started |
| 2 | Run the tests in CI | Catches breaks in under a minute, estimate | Low | Not started |
| 3 | Base the PD maths on time, not frames | Steadier when the camera slows down | Medium | Needs the rig |
| 4 | Fixed buffer in the firmware | Safer on long runs | Low | Optional, needs the rig |

## 1. Test the serial bridge

Use a fake serial port, so no board or pyserial is needed. Check that `send_angles` refuses NaN and infinity, sends `"pan,tilt\n"` once, skips a repeat, and does nothing quietly when no board is attached. Also check what happens when the cable is pulled mid-run.

## 2. CI

One job on Ubuntu that runs `pytest`. Pin actions by SHA and use a read-only token.

## 3. Time-based control

`step()` in `pd_controller.py` adds a correction to the last angle on every frame, and its derivative is per frame too. So the same gains move the servos about half as fast at 25 frames a second as at 50. The code assumes a steady loop of about 50.

1. Pass the time since the last frame into the controller. Use a monotonic clock, and limit very small and very large gaps.
2. Scale the correction by `dt / 0.02`, so nothing changes at 50 frames a second and the current gains stay valid. The derivative needs care: the change in error already grows with a longer frame, so scale the proportional part and leave the derivative part's total per second the same. Work it out on paper before coding.
3. Scale the target smoothing too, with `1 - (1 - a) ** (dt / 0.02)`. Otherwise the change only half works.
4. Test that one second of movement at 15, 30 and 50 frames ends close to the same angle, and that 50 matches today's output exactly.

**On the rig:** start with the servo horns off or travel limited, keep a hand on the power, then compare overshoot and settling before and after at two frame rates. **Rollback:** revert and restore the old gains together.

## 4. Firmware

Replace `String` and `readStringUntil` with a fixed character buffer that drops lines that are too long. Keep the 0 to 180 limit. Do this only if long runs show trouble.

## Handoff log

- 2026-12-26: Audited, plan written, nothing changed. Next: items 1 and 2 in one PR.
