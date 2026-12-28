# Vendor SDK reference points

<!-- cspell:ignore innolidarsdkcommon innolidarutils DSEYOND -->

`tests/data/sdk_reference.bin` holds synthetic packets for every supported
model, packet layout and return mode, together with the points the vendor
SDK's own conversion produces for them. `test_seyond_sdk_reference` decodes
the same packets with the same angle tables and requires every point to land
within a millimeter of the SDK's, on the same line.

The angle tables come from `synthetic_angle_tables.hpp`, which both sides
share. They vary with facet, set, receiver and encoder position, so an
indexing mistake moves points instead of hiding in a uniform table.

## Regenerating

The SDK is neither bundled nor needed to run the test. To regenerate the
fixture, build the SDK's `innolidarsdkcommon` and `innolidarutils` static
libraries in a local checkout, then configure this package with
`-DSEYOND_SDK_DIR=<checkout>`. That adds `seyond_sdk_reference_generator` and
the `seyond_sdk_reference_is_current` test, which fails if the committed
fixture differs from a fresh run:

```sh
colcon build --packages-select nebula_seyond_decoders \
  --cmake-args -DBUILD_TESTING=ON -DSEYOND_SDK_DIR=<checkout>
colcon test --packages-select nebula_seyond_decoders
```

When the output changes intentionally, copy
`build/nebula_seyond_decoders/sdk_reference.bin` over the committed file.
