# AI / ML Training — Opt-Out Posture

This repository explicitly **opts out** of being used for AI/ML training, fine-tuning, distillation, dataset construction, or retrieval-augmented generation corpora. This doc explains how the opt-out is communicated, why it has the form it has, and what contributors and downstream consumers need to know.

> **Scope:** The [academic license](../../LICENSE) permits using the stack as a research tool. It does not grant permission to train models on the code itself. Rights independently granted or provided by law remain unaffected.

## What this covers

The [notice](../../NOTICE) describes the reservation. The [AI crawler list](../../ai.robots.txt) and [repository crawler list](../../.github/robots.txt) communicate preferences, not technical access controls. Their effect depends on the platform, crawler and applicable law.

Research using perception models or independently collected experimental data is different from harvesting the software as training material. Check the terms for third-party models and data separately. For uses outside the applicable grant, contact the author via [commercial licensing](../../COMMERCIAL_LICENSE.md).

## Contributions and previous versions

Keep existing attribution, licensing and crawler notices intact. Verify that you have the right to submit your contribution for the project's academic and commercial licensing model before contributing. Previously granted permissions, third-party rights and statutory exceptions are not withdrawn by this notice.

## Updating the opt-out

If new AI training user-agents emerge, update `ai.robots.txt` and `.github/robots.txt`. If new TDM legislation lands in a relevant jurisdiction, add a reservation clause to `NOTICE` with a citation to the statute. Track the document history at the bottom of `NOTICE`.

The opt-out is a living posture; the codebase's terms can stiffen but should not be silently loosened.

## Related

- [`NOTICE`](../../NOTICE) — the canonical legal text
- [`LICENSE`](../../LICENSE) — Academic Research and Teaching License
- [`COMMERCIAL_LICENSE.md`](../../COMMERCIAL_LICENSE.md) — commercial terms
- [`PIPELINE_LICENSE.md`](../../PIPELINE_LICENSE.md) — proprietary subset
- [`ai.robots.txt`](../../ai.robots.txt) and [`.github/robots.txt`](../../.github/robots.txt) — machine-readable signals
- [EU Directive 2019/790](https://eur-lex.europa.eu/eli/dir/2019/790/oj) — the CDSM Directive whose Article 4(3) governs the EU TDM opt-out
- [ai.robots.txt project](https://github.com/ai-robots-txt/ai.robots.txt) — community convention this repo participates in
