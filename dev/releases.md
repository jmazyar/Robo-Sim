# Release Robo-Sim

The [Build/Release workflow](../.github/workflows/release.yml) builds the downloads and publishes them on the Releases page. You start every release by hand from the **Actions** tab. Nothing builds or publishes on push. A separate workflow, [Check](../.github/workflows/check.yml), runs the tests.

## Make a release

1. Push the commit you want to release. The release renders the README screenshots from it while the platforms build, and once the release is out saves those that changed, with CHANGES.md named for the version, as a commit of their own on the branch: run `git pull --rebase` afterwards. (The [Check](../.github/workflows/check.yml) workflow can still render them by hand, to see them before a release.)
2. On GitHub, open **Actions → Build/Release → Run workflow**.
3. Fill in the form:

   | Field | What it does |
   | --- | --- |
   | Use workflow from | The branch to build, usually `main`. |
   | Tag | For example `v0.1` or `v1.1.0`. Empty to publish the next patch version: after `v1.1.0` that is `v1.1.1`, and the first release is `v0.0.1`. Pre-releases don't count for this. Missing numbers count as zero: `v0.1` builds as version 0.1.0, while the tag and release keep the name `v0.1`. A suffix such as `v1.1.0-beta.1` marks the release as a pre-release. |
   | Platform checkboxes | The builds to include. The downloads table lists only the files that were built. A release that becomes the latest needs all of them, as the README's download links and the app's updater look for every file there; a pre-release can have fewer. |

4. Click **Run workflow**. The run builds the selected platforms. Each build lists its file sizes in the run summary. Last, it tags the commit and creates the release.

The tag is the only place the version is set: the manifests have none. The workflow writes the tag's version into `crates/robo-app/Cargo.toml` and `Cargo.lock` for that build only. Builds without a tag, local ones included, report version 0.0.0 and show **Development build** at the bottom of the panel. A release build shows **Version 1.1.0** there instead.

The run summary ends with **Published** and the release link. The workflow never leaves drafts: it fails the run if GitHub didn't make the release public.

The latest published release appears in the **Releases** box on the repository's home page. If that box is missing, click the gear next to **About** on the home page and tick **Releases** under "Include in the home page".

If a build fails, nothing is tagged or released. The Build/Release workflow doesn't run formatting, Clippy, or tests itself; instead, it publishes only code that passed its Check. The newest Check that ran, on the commit being released or one before it, must have passed. If it failed, if none ran, or if the commit's Check is still running, the run stops at once and says so. Checks that checked nothing, or were replaced by a newer one, don't count.

A tag whose release is already published is refused, and so is an existing tag on a different commit, so choose a new tag. So are version numbers that Cargo refuses, such as `v1.02`. These are checked before anything is built.

The release page text comes from [release-notes.sh](../.github/scripts/release-notes.sh): a short introduction, what's new, a downloads table with sizes, and getting-started steps. What's new is written by hand in [CHANGES.md](../CHANGES.md), never taken from commit messages: the page shows the section named like the tag, such as `## v0.0.1`, or else `## Unreleased`. Once a release is published, the workflow renames the **Unreleased** section to the release's version and starts a new, empty one ([changes-version.sh](../.github/scripts/changes-version.sh)), in the same commit as the new screenshots; a pre-release, such as `v1.1.0-beta.1`, leaves it as it is. GitHub's generated "What's Changed" list and "Full Changelog" link are left out. Edit release-notes.sh to change the wording. To preview it, run it with a tag, the repository, and a folder of files: `.github/scripts/release-notes.sh v1.0.0 jmazyar/Robo-Sim dist`.

## Platform downloads

| Target | File | Notes |
| --- | --- | --- |
| Windows x64 | `robo-sim-windows-x64.exe` | Single executable with the C runtime linked in. |
| Windows ARM64 | `robo-sim-windows-arm64.exe` | As above, for ARM devices. |
| Linux x64 and ARM64 | `robo-sim-linux-<arch>.tar.gz` | One executable, built on Ubuntu 22.04 for compatibility with older distributions. Needs a Vulkan driver at runtime. |
| Linux x64 and ARM64 | `robo-tools-linux-<arch>.tar.gz` | `robo-brain-node`, `robo-sim-node`, `robo-run`, `robo-test`, `robo-serve`, and `robo-check`, with the robot, scene, and suite files, the examples, and the Python modules in `python/` (`robosim.py`, `robosim_ai.py`, `robosim_voice.py`, `robosim_mcp.py` and `robosim_missions.py`), laid out as in the repository so that `PYTHONPATH=python python3 examples/wander.py` works. For robots and servers. The app's updater does not touch these. |
| macOS Intel and Apple silicon | `robo-sim-macos-universal.zip` | Universal `.app`, ad-hoc signed. Developer ID signing and notarization are separate from this workflow. |

The app's updater looks for these exact file names, and for `SHA256SUMS.txt`, in the latest published release, so keep them unchanged. It ignores prereleases, because GitHub's "latest release" never points at one. A build with an older version than the latest release offers to update to it.

## Signing

The Windows executable is unsigned, so SmartScreen may warn on first launch until the file builds reputation. To sign it, add a signing step after the Windows build with your certificate, for example with `signtool sign /fd SHA256 /tr <timestamp-url> /td SHA256`, before the upload step.

For macOS, replace the ad-hoc `codesign --sign -` step with your Developer ID identity, then notarize the ZIP with `xcrun notarytool submit` and staple the ticket.
