# dockerized-norlab (DN)

## Description

DN is the image builder side of
[Dockerized-NorLab project application (DNA)](https://github.com/norlab-ulaval/dockerized-norlab-project).
Dockerized-NorLab is a containerized development workflow for NorLab robotic software
engineering projects, leveraging Docker and the NVIDIA Container Toolkit.

## Layout

- `.env.build_matrix.main*` contain build matrix configuration related environment variables.
- `build_matrix_config/` contains mode based build matrix configuration dotenv files, organized
  by mode: `dev/` for development, `prod/` for production and `test/` for testing.
- `dockerized-norlab-images/` contains Dockerfiles, docker compose yaml files and any resources
  either available inside an image at build time or inside a container at runtime.
- `dockerized-norlab-scripts/` contains build system scripts, installers and other high-level
  utilities.
- `tests/` contains tests files.
- `tests/tests_bats/` contains N2ST bats framework files that are mainly used for unit-testing.
- `tests/tests_docker_dryrun_and_config/` contains integration tests.
- `utilities/` contains external libraries such as N2ST and NBS.
- `utilities/tmp/dockerized-norlab-project-mock` is used for cloning a fresh copy of a mock
  super project from https://github.com/norlab-ulaval/dockerized-norlab-project-mock.git on
  test execution.
- `.junie/plans/` contains the plans and `.junie/ai_artifact/reports/` the reports. Older
  references to `.junie/active_plans/`, `.junie/ai_artifact/plans/` or
  `.junie/ai_ignored/archive_plans/` now mean `.junie/plans/`; the file names did not change.

## Terminology

- **DN**: _Dockerized-NorLab_, i.e. the current repository.
- **DNA**: _Dockerized-NorLab project application_, the user side companion of DN.
- **N2ST**: the `norlab-shell-script-tools` library.
- **NBS**: the `norlab-build-system` library.
- **Super project**: a repository that installs and uses DNA.
  `dockerized-norlab-project-mock` is a mock of one.
- **CUDA**: A parallel computing platform and API that allows software to use graphics
  processing units (GPUs) for accelerated general-purpose processing.
- **NVIDIA Container Toolkit**: An extension of docker tailor-made for leveraging the host
  computer CUDA resources inside the container.

## Branches and commits

- Bleeding edge: `dev`
- Release: `main`
- Create a branch only when the user asks for one. Branch from the bleeding-edge branch.
- Name a branch `<type>-<short-description>-<ISSUE-ID>`, where `<type>` is a Conventional Commits
  type, e.g. `fix-arch-detection-logic-typo-NMO-840`.
- Never commit to a release, pre-release or bleeding-edge branch; send changes there through a
  pull request.
- Commit only when the user asks. Use a Conventional Commits message with `[ISSUE-ID]` in the
  subject.
- `CHANGELOG.md` and `version.txt` are generated from commit messages by `semantic-release`; do
  not edit them. For a breaking change, use `!` in the commit subject and include a
  `BREAKING CHANGE:` footer with the migration note.

## YouTrack

- Project key: `NMO`
- Execution-start state: `In Progress`
- Review state: `To Review`

Use these state names exactly and verify that they are permitted by the YouTrack field schema.

## How to run tests

```shell
# All unit tests (bats, in a Docker container)
bash tests/run_bats_core_test_in_n2st.bash
# One bats file
bash tests/run_bats_core_test_in_n2st.bash tests/tests_bats/<test file>.bats
# All integration tests
bash tests/run_all_dryrun_and_tests_scripts.bash
# All docker dry-run and config tests
bash tests/run_all_docker_dryrun_and_config_tests.bash
```
