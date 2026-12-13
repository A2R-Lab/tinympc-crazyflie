import os, pathlib as p, subprocess, concurrent.futures, hashlib

os.environ["GIT_LFS_SKIP_SMUDGE"] = "1"
repo = p.Path("data/busetto")
sha = "2d921b57d166fe2debe08a5d39bd07297c5abc39"
if not repo.exists():
    subprocess.run(
        [
            "git",
            "clone",
            "--filter=blob:none",
            "https://github.com/idsia-robotics/nanodrone-sysid-benchmark.git",
            repo,
        ],
        check=True,
    )
    subprocess.run(["git", "-C", repo, "checkout", sha], check=True)
assert (
    subprocess.check_output(["git", "-C", repo, "rev-parse", "HEAD"]).decode().strip()
    == sha
)


def one(f):
    rel = f.relative_to(repo)
    target = p.Path("data/raw") / rel.parent.name / f.name
    target.parent.mkdir(parents=True, exist_ok=True)
    pointer = subprocess.check_output(
        ["git", "-C", repo, "show", f"HEAD:{rel}"]
    ).decode()
    oid = pointer.split("sha256:")[1].split()[0]
    if not target.exists() or hashlib.sha256(target.read_bytes()).hexdigest() != oid:
        subprocess.run(
            [
                "curl",
                "-fsSL",
                "--retry",
                "2",
                "--max-time",
                "65",
                f"https://media.githubusercontent.com/media/idsia-robotics/nanodrone-sysid-benchmark/{sha}/{rel}",
                "-o",
                target,
            ],
            check=True,
        )
    assert hashlib.sha256(target.read_bytes()).hexdigest() == oid
    print(target, target.stat().st_size, flush=True)


if __name__ == "__main__":
    paths = sorted((repo / "data").glob("*/*.csv"))
    assert len(paths) == 15
    with concurrent.futures.ThreadPoolExecutor(5) as pool:
        list(pool.map(one, paths))
