/*
 * Part of omniserial. Distributed under the MIT licence: see LICENSE in the root of the
 * repository.
 */
#ifndef OMNI_VERSION_H
#define OMNI_VERSION_H

/*
 * The library version, under Semantic Versioning (https://semver.org).
 * RELEASING.md says what each part of the version promises. This header has no dependencies,
 * so it may be included on its own, and omni.h includes it.
 *
 * This header is the one place the version is written. tools/check_version.py validates that
 * OMNI_VERSION_STRING agrees with the numbers and pre-release identifier, and CI checks
 * release tags against it. OMNI_VERSION_PRERELEASE is empty in a release and otherwise names
 * the pre-release, such as "rc.1". Between releases main carries the next planned version
 * with the pre-release "dev".
 */
#define OMNI_VERSION_MAJOR 1
#define OMNI_VERSION_MINOR 0
#define OMNI_VERSION_PATCH 0
#define OMNI_VERSION_PRERELEASE "dev"
#define OMNI_VERSION_STRING "1.0.0-dev"

/* One number for comparisons in the preprocessor: 10000 for 1.0.0, 10203 for 1.2.3. */
#define OMNI_VERSION \
    ((OMNI_VERSION_MAJOR * 10000) + (OMNI_VERSION_MINOR * 100) + OMNI_VERSION_PATCH)

#endif /* OMNI_VERSION_H */
