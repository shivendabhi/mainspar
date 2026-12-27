# mainspar for Python

This package sizes small battery aircraft for a mission, compares concepts, and writes a report.

## Install the package

You need Python 3.11 or later and [Rust](https://rustup.rs) 1.93 or later, because the installation compiles the models. From the root of the repository, run this command:

```
python -m pip install ./python
```

### Windows with the GNU toolchain

If you use the GNU toolchain of Rust, the build can stop because it does not find `dlltool`. Use one of these solutions:

- Install the MSVC toolchain of Rust.
- Link the library that comes with Python. In PowerShell, set these variables before you install the package. Replace `C:\Python314` with the folder of your Python.

  ```
  $env:PYO3_USE_RAW_DYLIB = "0"
  $env:LIBRARY_PATH = "C:\Python314\libs"
  ```

## Run the example

```
python python/examples/deliver.py
```

The example compares four concepts that carry 2 kg over 100 km in one hour. It takes a minute or two, prints the takeoff masses, and writes `report.html` in the current folder.

## Next steps

- [Guide](../docs/guide.md): change the example for your own mission, and read the result.
- [Reference](../docs/reference.md): every input and result, with its unit and default.
