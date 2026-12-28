# mainspar for Python

The Python package gives you the whole mainspar library. The calculations run in compiled Rust.

## Install

There is no ready-made package yet, so the installation compiles the library. You need Python 3.11 or later and [Rust](https://rustup.rs) 1.93 or later. From the root of the repository, run:

```
python -m pip install ./python
```

To check the installation, run the example:

```
python python/examples/deliver.py
```

It compares four concepts for a delivery flight, and prints a takeoff mass for each after a minute or two.

### Windows with the GNU toolchain

With the GNU toolchain of Rust, the build can stop because it does not find `dlltool`. There are two ways around it:

- Install the MSVC toolchain of Rust, and use that.
- Link the library that comes with Python. In PowerShell, set these two variables before you install. Replace `C:\Python314` with the folder of your Python.

  ```
  $env:PYO3_USE_RAW_DYLIB = "0"
  $env:LIBRARY_PATH = "C:\Python314\libs"
  ```

## Use it

Start with the [guide](../docs/guide.md). It builds a study from scratch and then puts questions to it. The [reference](../docs/reference.md) lists every input and result.
