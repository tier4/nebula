# Vendor Material Provenance

The following numeric tables were extracted from the official public Seyond
lidar SDK (commit `73a24e98c283391b890cfd106e5cc13e9c9d7f5b`),
renamed and reformatted, and compared entry by entry with the source:

| Local symbol                     | SDK symbol                 | Numeric entries | Match                |
| -------------------------------- | -------------------------- | --------------: | -------------------- |
| falcon_ps_to_nps_adjustment      | kInnoPs2Nps                |            4680 | Exact decimal tokens |
| robin_w_ps_to_nps_adjustment     | robinW_kInnoPs2Nps         |           31680 | Exact decimal tokens |
| robin_elite_ps_to_nps_adjustment | robinElite_kInnoPs2Nps     |           15840 | Exact decimal tokens |
| robin_e2x_ps_to_nps_adjustment   | robinE2x_kInnoPs2Nps       |             165 | Exact decimal tokens |
| robinw_channel_mapping           | robinw_channel_mapping     |              48 | Exact values         |
| robinelite_channel_mapping       | robinelite_channel_mapping |              96 | Exact values         |

SHA-256 of the SDK files the tables were taken from (the Falcon correction
table, the Robin correction tables, and the packet utilities holding the
channel mappings):

```text
78bd064db3fbe8f39873861ca2cc44f0bdc534cf585a8b2e1350937706fde6ff
b864541ecdb955e0e1486ff16c297b7727d1e393e3be843f8f37039e35740d6d
f4d25cda532a2ceac588de3c391f68dc1642703cb1b1a5b7b768cd35e960f1c1
```

The original 2021 Innovusion notices are retained in the extracted headers.
The complete SDK license, including its 2024 Seyond notice and disclaimer, is
installed as `LICENSE.vendor`. This material is not Apache-licensed.

The decoder's packet layouts, angle interpolation and correction lookups are
written to reproduce the SDK's documented point conversion and are verified
against it by `tests/test_sdk_reference.cpp`; see
`tests/sdk_reference/README.md`. No other SDK source is included.

Each extracted header carries `SPDX-License-Identifier: BSD-2-Clause` alongside
the retained Innovusion notice, and `package.xml` declares the grant as
`<license file="LICENSE.vendor">BSD-2-Clause</license>` beside the package's
Apache 2 license. The repository root `NOTICE` lists these files as the
distribution's third-party material.
