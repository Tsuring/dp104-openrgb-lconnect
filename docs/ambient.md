# DP104 ambient lighting

The optional PLC overlay mirrors host colors onto the light above the arrow keys. It works with Twinkle and follows other direct effects too. OpenRGB still sends one 104-key frame. The keyboard's ambient on/off setting and brightness remain in control.

## How it works

- [The mirror](../src/firmware/thumb_ambient_mirror.thumb) runs on the completed key serializer path. It reads the last 25 GRB triplets from the physical key buffer (zero-based slots 79 through 103, including the arrow keys). This projection assigns one sample to each logical ambient output. It does not assume a measured physical order for the diffusers.
- For each channel, the mirror computes `(channel * ambient_brightness) >> 10`. At the tested brightness range of 0–80 the result is 0–19. Dim values can round to zero. The two serializers run sequentially from the same frame. Their electrical phase difference has not been measured.
- [The gate](../src/firmware/thumb_ambient_gate.thumb) leaves the built-in effect buffer intact and prevents competing updates to the ambient output while the host owns it. The mirror skips diagnostic pulses. When direct control ends or ambient lighting is disabled, it hands the output back to the built-in renderer on the next dirty frame.
- The two routines share the first reserved byte after `override_active` and `diagnostic_active` in the pinned PLC state. The gate shares the existing setter predicate's 22-byte slot. The mirror uses the final 64 bytes of relocated table A. Its temporary buffer reuses 32 bytes of expired key serializer locals and another 48 stack bytes. Including the ambient serializer, the active path needs up to 104 additional stack bytes. On-board stack headroom has not been measured.

## Offline verification

The [builder](../tools/build_plc_ambient.py) accepts only the exact circular-RX PLC image below. A stock image or another build reporting version 1.2.1 cannot substitute for it. No vendor firmware, generated images, hardware updater or saved profiles are included.

With Python 3.11, `keystone-engine==0.9.2` and `capstone==5.0.9`, the following checks need no keyboard or firmware file. They check the assembled code, placement, branches, state references and rejection of an invalid base.

```sh
python -B tools/build_plc_ambient.py
python -B tests/test_plc_ambient.py
```

To verify the full image, supply your own reviewed base. The second command also requires Linux with `/usr/bin/qemu-arm` or Windows with that executable in the Ubuntu WSL distribution. The tests use synthetic RAM and skip peripheral initialization.

```sh
python -B tools/build_plc_ambient.py /path/to/circular-rx.uf2
python -B tests/test_plc_ambient.py /path/to/circular-rx.uf2
```

The builder checks the input and output SHA-256 digests and parses the rebuilt UF2 in memory. Its optional `--emit` flag writes a new file under `build/firmware/plc-ambient/` and refuses to overwrite an existing file. It never opens a device.

| UF2 image | SHA-256 |
| --- | --- |
| Circular-RX input | `db3e89e9e89b50b495803e4d3275fe3459526bd5a3941ba407a7ef1441ad93c2` |
| Ambient output | `90de73d9abd16644b74667b52650f46370b401e60b5554dc17a7c9e9fd23a3c1` |

## Validation scope

The differential test covers 152 cases and a nine-step handoff sequence. The 104-key output waveforms matched the baseline. On one physical DP104, the operator confirmed that the ambient lighting followed Twinkle and that key lighting and typing worked. The host recorded 206 additional committed frames without a transfer failure during a short observation. Long-term stability, recovery from a non-booting PLC and exact optical timing remain unverified.
