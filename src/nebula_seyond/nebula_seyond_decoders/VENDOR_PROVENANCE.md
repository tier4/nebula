# NPS Table Provenance

The three renamed/reformatted numeric tables were compared, entry by entry, with
the official public Seyond SDK at commit
`73a24e98c283391b890cfd106e5cc13e9c9d7f5b` on 2026-11-29:

| Local table                    | Public symbol        | Numeric entries | Match                |
| ------------------------------ | -------------------- | --------------: | -------------------- |
| falcon_ps_to_nps_adjustment    | kInnoPs2Nps          |            4680 | Exact decimal tokens |
| robin_w_ps_to_nps_adjustment   | robinW_kInnoPs2Nps   |           31680 | Exact decimal tokens |
| robin_e2x_ps_to_nps_adjustment | robinE2x_kInnoPs2Nps |             165 | Exact decimal tokens |

Public sources:

- [Falcon table](https://raw.githubusercontent.com/Seyond-Inc/inno-lidar-sdk/73a24e98c283391b890cfd106e5cc13e9c9d7f5b/src/sdk_common/nps_adjustment.h)
- [Robin tables](https://raw.githubusercontent.com/Seyond-Inc/inno-lidar-sdk/73a24e98c283391b890cfd106e5cc13e9c9d7f5b/src/sdk_common/robin_nps_adjustment.h)
- [SDK license](https://raw.githubusercontent.com/Seyond-Inc/inno-lidar-sdk/73a24e98c283391b890cfd106e5cc13e9c9d7f5b/LICENSE)

SHA-256 of the downloaded public headers, respectively:

```text
78bd064db3fbe8f39873861ca2cc44f0bdc534cf585a8b2e1350937706fde6ff
b864541ecdb955e0e1486ff16c297b7727d1e393e3be843f8f37039e35740d6d
```

The original 2021 Innovusion notices are retained in the extracted headers.
The complete public SDK license, including its 2024 Seyond notice and disclaimer,
is installed as `LICENSE.vendor`. These vendor tables are not Apache-licensed.
This provenance establishes the public source grant for these matched tables;
it does not assert a redistribution grant for other internal SDK 3.103.8 content.

Each extracted header carries `SPDX-License-Identifier: BSD-2-Clause` alongside
the retained Innovusion notice, and `package.xml` declares the grant as
`<license file="LICENSE.vendor">BSD-2-Clause</license>` beside the package's
Apache 2 license. The repository root `NOTICE` lists these tables as the
distribution's third-party material.
