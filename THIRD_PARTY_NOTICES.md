# Third-party notices

Components of flow5 (Axis fork) that carry their own licence terms in addition to flow5's GPL.

## NeuralFoil neural network weights (MIT)

`flow5-lib/objects2d/analysis2d/neuralfoil_weights.cpp` contains the weights of the NeuralFoil "medium" model
(nn-medium.npz and scaled_input_distribution.npz, NeuralFoil v0.3.x, <https://github.com/peterdsharpe/NeuralFoil>),
converted from float32 without change. They are compiled into every binary package of flow5 and used by the polar
surrogate (viscous extension 13, `flow5-lib/objects2d/analysis2d/neuralfoil.cpp`). The inference code and the CST
(Kulfan) fit are a C++ port of NeuralFoil and of the corresponding AeroSandbox functions (same author, MIT licence;
its licence text follows below).

Reference: P. D. Sharpe and R. J. Hansman, "NeuralFoil: an airfoil aerodynamics analysis tool using
physics-informed machine learning", arXiv 2503.16323.

Licence text of NeuralFoil (LICENSE of the NeuralFoil repository):

    MIT License
    
    Copyright (c) 2023-2023 Peter Sharpe
    
    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:
    
    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.
    
    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.

## UIUC low-Reynolds-number airfoil data (test and validation data only)

`tests/data/validation/` holds data extracted from the UIUC Low-Speed Airfoil Tests (LSAT, volumes 1 and 5) and
design coordinates from the UIUC airfoil coordinate database (<https://m-selig.ae.illinois.edu/ads/coord/>). They are
used by the validation scripts and tests only and are **not part of the binary packages**.

Terms (from the UIUC archives, README0N.TXT): the data are copyrighted but free to use and redistribute if the
volume is cited and the UIUC Low-Speed Airfoil Test program is stated. Each CSV carries the citation, URL and
conditions in its header; see `tests/data/validation/README.md`. The archives state that the coordinate files are
not covered by the GPL; no explicit licence was found for them.

## AeroSandbox (CST/Kulfan fit, ported)

Source: https://github.com/peterdsharpe/AeroSandbox (LICENSE.txt, fetched 2026-12-10).

```
MIT License

Copyright (c) 2019-2023 Peter Sharpe

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
