# Decisions of the Copper and Code fork

Decisions taken in this fork, newest first, each with its date and its reason. This file is the
fork's own: QEMU and 2xs/qemu-rp2040-pico have none like it, and QEMU's manual (the `.rst` files
of this folder) does not include it.

## 2026-12-08: QEMU's "Repo Lockdown" workflow is removed from this fork

After it was switched off (the entry below), `.github/workflows/lockdown.yml` is taken out of the
tree. Switched off, it did nothing, but the switch is a setting of the repository that no file
shows: someone who turned the workflow on again, or a copy of this repository made elsewhere,
would have had the fork's pull requests closed and locked with QEMU's note about a read-only
mirror. This fork is not a mirror of QEMU and takes its changes by pull request.

`MAINTAINERS` still names the file, under "Build and test automation": it is QEMU's list of who
maintains what, read by `scripts/get_maintainer.pl`, and a line that matches no file does nothing
there. It is left as upstream has it, one difference less to carry.

At the next merge of upstream the file comes back only if upstream changed it meanwhile (git then
asks, with a conflict): remove it again.

## 2026-12-08: QEMU's "Repo Lockdown" workflow is switched off in this fork

`.github/workflows/lockdown.yml` came with QEMU's tree. QEMU keeps GitHub as a read-only mirror, so
that workflow answers every pull request opened there with a note saying so, then locks and closes
it. In this fork it was active too, and would have closed the fork's own pull requests, which is
how changes are published here. The owner had it switched off in the repository's settings
(Actions, "Disable workflow"; GitHub now lists it as `disabled_manually`). The file is still in
the tree, as upstream has it: a workflow that is switched off stays so whatever the file says.

It could not be removed by a pull request first: the workflow runs as the target branch has it,
so the pull request that removes it would have been closed by it.

## 2026-12-08: the fork's note in a README.md of its own, QEMU's README.rst untouched

The repository had one README, QEMU's `README.rst`, and GitHub showed it as the page of the
repository: nothing said what this fork is. The note is a new `README.md` at the root, and
`README.rst` stays as it is.

Why a second file and not a note inside `README.rst`: upstream's text stays whole, with nothing to
carry over at the next merge. Why `README.md` at the root: when a folder has both, GitHub shows
`README.md`. This was read on 2026-12-08 from GitHub itself (`GET /repos/{owner}/{repo}/readme`)
for two repositories that have both files at the root, lcgamboa/qemu and
Copper-And-Code/qemu-picsimlab: the answer was `README.md` for both, and `README.rst` for this
repository, which had only that. It could not be tried on this repository before publishing.

The note ends with a link to `README.rst`, since the page no longer shows it.
