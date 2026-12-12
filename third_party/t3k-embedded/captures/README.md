# Test captures

The captures the accuracy test runs (see [`test/accuracy`](../accuracy)). Each
amplifier is here twice, as its A2-Lite and its A2-Full capture.

| Files | Gear |
|---|---|
| `5153-*.namb` | Boosted EVH 5153 |
| `ac10-*.namb` | Vox AC10 |
| `ampeg-*.namb` | Ampeg V-2 |
| `deluxe-*.namb` | Fender Deluxe Reverb |
| `dumble-*.namb` | Dumble Overdrive Special |
| `jc-*.namb` | Roland JC-120 |
| `jcm-*.namb` | Marshall JCM800 |

They are the demo models of TONE3000's
[nam-wasm](https://github.com/tone-3000/nam-wasm)
player (`library/models`), converted with `nam2namb --slim 0` (A2-Lite) and
`nam2namb --slim 0.75` (A2-Full).
