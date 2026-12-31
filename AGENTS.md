# microLA development guidance

Follow [CONTRIBUTING.md](CONTRIBUTING.md) for build, test, formatting,
and documentation conventions.

## Doxygen function documentation

- Every function Doxygen block must document each named argument with an
  `@param` entry using the name from the declaration. Describe what the
  caller passes and any applicable units, valid ranges, or lifetime
  requirements. Use `@param[in]`, `@param[out]`, or `@param[in,out]` where
  direction matters. Document template parameters separately with `@tparam`.

## Fixed-point integration

Keep container algorithms in microLA and fixed-point scalar arithmetic in
microFPlib. Enable `MICROLA_BUILD_FIXED_POINT_TESTS` when changing the optional
adapter. The core microLA target and umbrella header must stay independent of
microFPlib.

## Licensing

- License all first-party code exclusively under Apache-2.0. Start source,
  build and script files with the SPDX file copyright and license lines
  used in this repository, after a shebang where present.
- Use the actual copyright holder and year. Keep existing attributions.
  Do not repeat copyright, author or licensing text in Doxygen blocks.
- Keep the official Apache text in `LICENSE` and `LICENSES/Apache-2.0.txt`
  unchanged. Keep attribution in `NOTICE` and AI disclosures in
  `AI_DISCLOSURE.md`.
- Preserve third-party terms. Record bundled exceptions in `REUSE.toml`,
  `LICENSES/`, the notice and the licensing check. Use REUSE annotations
  for formats without suitable comments. Never relabel vendor code.
- Run `python3 scripts/check_licenses.py` with the REUSE tool installed.
  Update package metadata and include `LICENSE` and `NOTICE` in distributions.
