Baseline failed offline (synopsys-usb-otg). Next translate and check cache. #27/#60 not verified.
Host baseline passed. Port translation complete. Next compare pristine ARM objects.
Source and tests translated. Next run checks and compare ARM objects.
ARM objects and tick identical, including .text and .rodata. Full firmware still blocked. Python 49+30 passed, spec OK. Next check Rust workspace.

## Stopped by the user, 25 December 01:20
Translation written, kernel objects identical, Python tests passed. Still to do: Rust workspace and firmware tests (USB crates missing: copy software/build/cargo from the worktree armcheck), then review that only comments and messages changed.
