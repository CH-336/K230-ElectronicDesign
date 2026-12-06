# 2026 H project instructions for AI assistants

Read `AI_START_HERE.md`, `README.md`, `docs/版本谱系与证据索引_20260807.md`
and `docs/比赛现场信息待补录.md` before acting. Read `PROJECT_CONTEXT.md` and
`TASKS.md` before changing code.

## Historical integrity

- Preserve the scoring excerpt in `docs/H题_第一项要求摘录.md`.
- Keep K230-H01-H09 and STM32-H01-H22 candidates as history; copy to a new ID
  instead of overwriting.
- Keep K230-H08O, STM32-H10T1J and STM32-H11 frozen.
- The owner confirms competition-final vision K230-H08O and balance STM32-H20.
  H22 is not the competition-final balance firmware. The line-following version
  remains unknown.
- Do not modify `shared/canmv_official/`.

## Evidence

- Provincial first prize: user-reported on 2026-08-07, pending official proof.
- H11 + H08O: very good user hardware feedback; no complete raw official timing
  or maximum-error record is archived.
- H10T1J + H08O: user-confirmed preserved task-4/5 pair with real-hardware video;
  not a formal judge result.
- H20 + H08O: user-confirmed competition-final balance/vision pair; no device
  readback, formal timing or maximum-error record is archived.
- Compilation and simulation are not hardware verification.

## Hardware safety

- K230 frames are `$B,+03.42#` / `$N#`, 115200 8N1, left negative/right positive.
- Emm uses UART `0xFD` absolute-position commands; do not mix X `0xFB` motion.
- Do not flash, send motor commands or write registers without explicit permission.
- For any future hardware test, start with no ball and lifted/disconnected wheels,
  then progress through the staged plan in `docs/复现与继续开发指南_20260807.md`.

## Public sharing

Follow `docs/公开发布检查清单_20260807.md`. Historical K230 candidates contain
plaintext AP configuration and old logs contain personal paths. Do not expose
credentials or personal data merely because a file exists in the local archive.
