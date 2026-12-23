# Changelog

All notable changes to this repository will be documented in this file.

## Unreleased

### Added

- Initial portable GNC repository structure.
- GNC Master Plan Version 2.1.
- Sun Devil Rocketry source-revision record.
- Upstream reference directory.
- Initial architecture and documentation directories.

### Fixed

- MEKF covariance prediction uses the exact rotation in the transition matrix.
  The first-order form made attitude covariance grow while the vehicle spun. In
  a replay of a rocket flight log it overflowed about 75 s after liftoff.
