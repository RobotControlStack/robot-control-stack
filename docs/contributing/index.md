# Contributing

We welcome contributions to the Robot Control Stack!

## Development Setup

1.  Clone the repository.
2.  Install dependencies (see [Getting Started](../getting_started/index.md)).

## Development Tools

Install the development dependencies:
```shell
# from root directory
pip install -ve . --group dev
```

We provide a `Makefile` with several useful commands for development.

### Python

- **Formatting**:
  ```shell
  make pyformat
  ```
  Uses `isort` and `black` to format code.

- **Linting**:
  ```shell
  make pylint
  ```
  Runs `ruff` and `mypy`.

- **Testing**:
  ```shell
  make pytest
  ```
  Runs the test suite.

- **Type Stubs**:
  ```shell
  make stubgen
  ```
  Generates Python type stubs for the C++ bindings.

### C++

- **Formatting**:
  ```shell
  make cppformat
  ```
  Uses `clang-format` to format C++ code.

- **Linting**:
  ```shell
  make cpplint
  ```
  Runs `clang-tidy`.

### General

- **Commit**:
  ```shell
  make commit
  ```
  Uses `commitizen` to help you create conventional commits.

### Building Wheels

Wheels are built with [cibuildwheel](https://cibuildwheel.pypa.io) inside the
manylinux containers that are also used for the PyPI releases, so `docker` is
required. Only `rcs-core` and the C++ extensions (`rcs_fr3`, `rcs_panda`,
`rcs_so101`) have platform specific wheels, all other extensions are pure Python.

```shell
# rcs-core wheels for the architecture of this machine -> wheelhouse/core
make buildcorewheels
# C++ extension wheels, built against the rcs-core wheels from the previous step -> wheelhouse/cpp_extensions
make buildcppextensionwheels
# pure Python extension wheels -> wheelhouse/py_extensions
make buildpyextensionwheels
```

Every wheel is import checked after it is built. The C++ extension wheels are
checked against the `rcs-core` wheel from the previous step, not the one on PyPI.
The full test suite runs in the regular CI jobs.

To build for other architectures, pass them comma separated in `ARCHS`. Foreign
architectures run emulated in QEMU, which has to be registered with the kernel
first. `make setupqemu` does that with a privileged docker container and has to
be repeated after a reboot; `sudo apt install qemu-user-static` registers it
permanently instead. Neither is needed on aarch64 machines or with Docker
Desktop. Emulated builds are slow, so restrict the Python versions with
`CIBW_BUILD` while testing:

```shell
make setupqemu
make buildcorewheels ARCHS=x86_64,aarch64 CIBW_BUILD="cp312-*"
make buildcppextensionwheels ARCHS=x86_64,aarch64 CIBW_BUILD="cp312-*"
```

Upload with `make uploadcorewheels`, `make uploadcppextensionwheels` and
`make uploadpyextensionwheels`. They upload to TestPyPI unless
`PYPI_REPOSITORY=pypi` is set.

## Code Style


- **Python**: We use `ruff` for linting and formatting.
- **C++**: We use `clang-format` and `clang-tidy`.

## Commit Messages

We follow the **Conventional Commits** specification. This allows us to automatically generate changelogs and determine semantic versioning.

**Format**: `<type>[optional scope]: <description>`

**Types**:
- `feat`: A new feature
- `fix`: A bug fix
- `docs`: Documentation only changes
- `style`: Changes that do not affect the meaning of the code (white-space, formatting, etc)
- `refactor`: A code change that neither fixes a bug nor adds a feature
- `perf`: A code change that improves performance
- `test`: Adding missing tests or correcting existing tests
- `build`: Changes that affect the build system or external dependencies
- `ci`: Changes to our CI configuration files and scripts
- `chore`: Other changes that don't modify src or test files

**Examples**:
- `feat(fr3): add support for new gripper`
- `fix(sim): fix collision detection bug`
- `docs: update installation instructions`

See [conventionalcommits.org](https://www.conventionalcommits.org/) for more details.

## Pull Requests

1.  Fork the repo and create a new branch for your feature or fix.
2.  Make your changes and commit them using the conventional commit format.
3.  Push your branch and open a Pull Request.
4.  Ensure all CI checks pass.
