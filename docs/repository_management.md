# GitHub 저장소 및 팀 코드 관리 가이드

**GitHub 저장소:** [`jhc1000/dummy_wheelleg`](https://github.com/jhc1000/dummy_wheelleg) (공개, 기본 브랜치 `main`)  
**작성일:** 2026-12-22

이 문서는 공개 GitHub 저장소 `dummy_wheelleg`에서 팀원이 작업 브랜치와 PR을 사용하고, 팀장 승인을 거쳐 `main`에 변경을 반영하도록 운영하는 방법을 정리한다. GitHub 기능과 정책은 변경될 수 있으므로 실제 공개 시 공식 문서를 다시 확인한다.

## 현재 상태와 공개 전 주의점

- 실행 환경이 프로젝트의 `.git` 경로를 읽기 전용으로 마운트하므로 Git 메타데이터는 프로젝트의 `.git-data/`에 분리했다. `GIT_DIR`과 `GIT_WORK_TREE` 환경 변수를 사용해야 한다. 상위 `/home/chan` 저장소를 remote로 설정하거나 push하지 않는다.
- 저장소 [`jhc1000/dummy_wheelleg`](https://github.com/jhc1000/dummy_wheelleg)는 공개이며 기본 브랜치는 `main`이다. 팀장 계정은 `jhc1000`이다.
- `main`에 classic branch protection rule을 만들었다. PR 필수, 승인 1개, Code Owner 승인 필수, 새 커밋에서 stale 승인 해제, 대화 해결을 적용했다. 관리자 우회는 팀장에게 허용했으며 force push 및 삭제는 계속 금지한다. GitHub 설정에서 규칙이 `main` 한 개 브랜치에 적용됨을 확인했다.
- `.github/CODEOWNERS`는 프로젝트 전역 소유자로 `@jhc1000`을 지정한다. 다른 멤버는 아직 collaborator로 초대하지 않았다.
- 현재 `build/`, `install/`, `log/`는 colcon 빌드 산출물이므로 버전 관리에 넣지 않는다.
- 저장소 루트 README, `.gitignore`, Apache-2.0 `LICENSE`를 추가했다. ROS 패키지의 라이선스 메타데이터도 `Apache-2.0`으로 맞췄다. 이 실행 환경은 `.git`을 읽기 전용 마운트로 제공하므로 Git 메타데이터는 `.git-data/`에 따로 두었다. 제3자 자료의 별도 라이선스와 저작권 고지는 계속 확인·보존한다.
- `docs/media/gazebo_demo_720.gif`는 약 28 MB다. GitHub 일반 Git 파일 제한보다 작지만, 반복 변경 시 Git 이력이 커진다. 공개 전에 GIF 최적화나 영상의 Release/별도 보관을 검토한다.

## 추천 저장소 구조

```text
dummy_wheelleg_ws/
├── .github/
│   ├── ISSUE_TEMPLATE/
│   ├── PULL_REQUEST_TEMPLATE.md
│   ├── CODEOWNERS
│   └── workflows/ros2-ci.yml
├── .gitignore
├── .git-data/              # 현재 실행 환경 전용 별도 Git 메타데이터
├── LICENSE                 # Apache License 2.0 전문
├── README.md
├── docs/
│   ├── exec.md
│   ├── progress.md
│   ├── repository_management.md
│   └── media/
└── src/
    ├── robot_can/
    ├── robot_control/
    ├── robot_description/
    ├── robot_gazebo/
    ├── robot_interfaces/
    └── robot_ui/
```

현재처럼 ROS 패키지가 같은 배포판과 인터페이스를 공유하는 동안은 한 저장소(monorepo)에 패키지를 함께 두는 편이 변경을 한 PR에서 검토하고 빌드하기 쉽다.

## 1. 독립 Git 저장소 준비 및 GitHub 게시

상위 `/home/chan` Git 저장소와 프로젝트 이력을 분리한다. 현재 `/home/chan/dummy_wheelleg_ws`에 전용 `.git-data/`를 두고, 코드와 문서를 담은 첫 커밋을 `main`으로 push했다. 이후 Git 명령은 아래 환경 변수를 지정한다.

```bash
export GIT_DIR="$PWD/.git-data"
export GIT_WORK_TREE="$PWD"
git rev-parse --show-toplevel
git add .gitignore LICENSE README.md src/ docs/
git status --short
git diff --cached --stat
```

일반적인 개발 환경에서 `.git` 경로를 사용할 수 있다면 새 복사본에서 `git init -b main`으로 시작하면 된다. 여기서는 실행 환경이 `.git`을 읽기 전용으로 마운트해 `.git-data/`를 사용한다. 다른 환경에서 계속 작업하려면 프로젝트 파일을 새 경로에 복사하고 `.git-data/`는 제외한 뒤, 새 경로에서 표준 `git init -b main`을 실행한다.

초기 업로드 때 상위 폴더와 빌드 산출물이 제외된 것을 확인했다. GitHub에서 이름 `dummy_wheelleg`으로 생성하고 visibility를 `Public`으로 설정한 뒤 `https://github.com/jhc1000/dummy_wheelleg.git`을 `origin`으로 연결했다. 첫 커밋 `b059dcf`를 `main`으로 push했다. 이후 작업은 이 브랜치 흐름으로 진행한다.

**기존 상위 저장소를 프로젝트 저장소처럼 재사용하지 않는다.** 상위 저장소에 원격 주소가 있더라도 그것이 이 프로젝트 전용 저장소라는 뜻은 아니다.

## 2. `.gitignore` 관리

루트 `.gitignore`는 생성물과 개발자 개인 환경을 제외하되, 빌드에 필요한 소스·설정·모델·문서는 보존한다. 현재 추가한 파일은 다음을 제외한다.

- colcon 생성 디렉터리: `build/`, `install/`, `log/`, `.colcon/`
- Python 캐시와 테스트 결과: `__pycache__/`, `*.py[cod]`, `.pytest_cache/`, coverage 산출물
- 로컬 가상환경과 비밀 설정: `.venv/`, `venv/`, `.env*`
- 로컬 ROS 상태와 녹화 파일: `.ros/`, `bags/`, `*.bag`, `*.db3`, `*.mcap`, `*.sqlite3`
- 에디터/OS 임시 파일과 로그

검증할 점:

1. URDF/Xacro, YAML, launch, 인터페이스 정의, 테스트와 데모 이미지는 ignore 대상이 아닌지 확인한다.
2. `.env.example`처럼 비밀이 없는 설정 예시는 저장소에 남기고 실제 토큰·비밀번호는 커밋하지 않는다.
3. 이미 추적된 빌드 파일은 `.gitignore`만으로 추적 해제되지 않으므로 `git ls-files`로 확인한다.
4. rosbag, 영상, 대형 모델은 코드와 분리할지 결정한다. GitHub 일반 저장소는 50 MiB 초과 파일에 경고하고 100 MiB 초과 파일은 차단한다. Git LFS를 쓰면 팀원도 LFS를 설치해야 하고 용량/전송량을 관리해야 한다.

## 3. README와 공개 설명

루트 `README.md`는 처음 온 팀원이 목적과 실행 방법을 빠르게 찾도록 구성한다.

- 프로젝트 한 문단 소개, 현재 구현 범위, 미구현 항목
- 패키지 역할 표와 시스템/노드 아키텍처
- 지원 ROS 배포판, OS, 의존성, rosdep/colcon 설치·빌드 방법
- RViz, Gazebo, Dummy CAN, UI, Monitoring 실행 명령과 각 경로의 제한
- 시연 자료, 문서 링크, 테스트/검증 상태와 알려진 제한
- 라이선스와 기여 방법

README 명령은 실제 패키지의 entry point와 launch 파일 이름에 맞춘다. 하드웨어 검증이 필요한 경우 Dummy CAN/Gazebo만으로 검증했다고 표현하지 않는다. 현재 README 초안은 [`README.md`](../README.md)를 참고한다.

## 4. LICENSE와 패키지 메타데이터

공개 저장소라고 해서 재사용 권한이 자동으로 주어지는 것은 아니다. 라이선스가 없으면 GitHub 이용자는 코드를 보고 fork할 수 있지만, 별도 허가 없이 재사용·배포 권리가 부여된 것은 아니다. [GitHub 라이선스 안내](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/licensing-a-repository)

이 저장소는 Apache License 2.0을 선택했다. 이 라이선스는 저작물의 사용·수정·배포를 허용하고 저작권 및 기여자의 일부 특허 청구에 대한 라이선스를 부여한다. 재배포 시 LICENSE 사본을 제공하고, 수정 파일에 변경 사실을 표시하며, 관련 저작권·특허·상표·귀속 고지를 보존해야 한다. 상표 사용 허가나 보증은 제공하지 않는다. 특허 침해 소송을 제기하면 해당 저작물에 대해 부여된 특허 라이선스가 종료될 수 있다. 자세한 조건은 루트 [`LICENSE`](../LICENSE) 전문을 따른다.

적용 및 유지 절차:

1. 팀원이 기여한 코드와 자료를 공개할 권한을 확인한다. 이 저장소는 Apache-2.0을 적용했다.
2. Apache-2.0 전문을 루트 `LICENSE`에 보존한다.
3. 각 패키지 `package.xml`의 `<license>`와 Python `setup.py`의 `license` 값은 `Apache-2.0`으로 맞춘다. `TODO: License declaration`을 남기지 않는다.
4. 외부 자료가 다른 라이선스를 쓰면 출처와 조건을 파일 또는 `THIRD_PARTY_NOTICES.md`에 기록한다. 외부 저작권 자료의 조건을 루트 라이선스로 임의 변경하지 않는다.
5. README License 절과 저장소 설정이 일치하는지 확인한다. 라이선스가 다른 외부 구성요소를 발견하면 출처와 적용 범위를 문서화하고 기존 고지를 보존한다.

## 5. 브랜치, Issue, PR 운영

### 브랜치

- 기준 브랜치는 `main` 하나로 시작한다. 안정된 배포 지점은 Git tag/release로 표시한다.
- 팀원마다 GitHub 사용자 이름 그대로 개인 통합 브랜치를 한 개 만든다(예: `chan-dev`). 이 브랜치는 팀원의 작업 결과를 모으는 곳이며 `main`과 구분한다.
- Issue마다 개인 브랜치에서 `feature/<issue>-<summary>`, `fix/<issue>-<summary>`, `docs/<issue>-<summary>` 형식의 작업 브랜치를 만든다. 작업 브랜치의 PR 대상은 해당 팀원의 개인 브랜치다.
- 개인 브랜치에서 `main`으로 별도의 최종 PR을 열어 기본 코드를 갱신한다. `main` 보호 규칙은 그대로 적용되므로 팀장 Code Owner 승인을 받아야 한다.
- Issue 한 개의 목표를 한 작업 브랜치에서 다룬다. 관련 없는 기능이나 정리를 한 PR에 섞지 않는다.
- PR 전 본인 브랜치에서 `main` 변경을 반영하고, 충돌은 feature branch에서 해결한다.
- PR이 merge된 뒤 원격 작업 브랜치를 정리하는 일은 관리자만 수행한다. 팀원용 작업 방법은 [팀원 가이드](team_member_guide.md), 관리자용 삭제 절차는 아래를 참고한다.

### 원격 작업 브랜치 삭제 (관리자 전용)

삭제 전에 `git branch --merged main`으로 대상 브랜치가 `main`에 merge됐는지 확인한다. `docs/update-management-guide`는 이미 `main`에 반영되어 삭제할 수 있다. 이 환경의 checkout에서는 먼저 Git 메타데이터 위치를 지정한다. 일반 clone을 쓰는 관리자는 `export` 두 줄을 생략한다.

```bash
export GIT_DIR="$PWD/.git-data"
export GIT_WORK_TREE="$PWD"

git switch main
git pull --ff-only origin main
git branch --merged main
git branch -d docs/update-management-guide
git push origin --delete docs/update-management-guide
git fetch --prune
```

`git branch -d`는 merge되지 않은 로컬 브랜치 삭제를 거부한다. 이 검사를 우회하는 `-D`는 사용하지 않는다. 로컬 브랜치와 GitHub 원격 브랜치는 별도로 삭제한다.

### Issues와 Project board

Issue에는 문제/목표, 완료 조건, 영향 패키지, 예상 인터페이스 변경, 재현 단계 또는 참고자료를 적는다. 라벨은 `control`, `simulation`, `ui`, `interfaces`, `vision`, `docs`, `bug`, `feature` 같은 영역/종류와 별도로 팀원마다 `owner:<github-username>` 형식의 담당자 라벨을 만든다. 실제 담당자는 GitHub Assignees에도 지정한다. Project board는 `Backlog → Ready → In progress → Review → Done`으로 운영하고 각 항목에 담당자와 우선순위를 둔다.

### Pull Request

PR 본문에는 연결 Issue, 변경 목적, 변경된 package/node/launch/config, 인터페이스 영향, 실행한 빌드·테스트·시뮬레이션 결과, 미실행 검증과 이유, 동작/안전 영향, 화면이나 로그를 기록한다.

한 PR은 하나의 리뷰 단위로 유지한다. `robot_interfaces` 변경은 해당 메시지를 쓰는 publisher, subscriber, service/action client/server, 설정과 문서를 같은 PR에서 함께 수정한다.

GitHub PR은 변경 토론, 코드 검토, 자동 checks를 merge 전에 모아준다. [Pull Requests](https://docs.github.com/en/pull-requests/get-started/about-pull-requests)와 [템플릿/Code Owners](https://docs.github.com/en/pull-requests/reference/managing-and-standardizing-pull-requests)를 참고한다.

## 6. `main` 보호 및 접근 권한

팀원(Write 권한)은 `main`에 직접 push하거나 팀장 승인 없이 PR을 merge할 수 없다. PR에는 승인 1개와 Code Owner 승인이 필요하며, 프로젝트 Code Owner는 팀장 `@jhc1000`이다. 팀장은 저장소 관리자이므로 관리자 우회를 사용해 팀원 승인 없이 본인 변경을 merge하거나 직접 push할 수 있다.

현재 저장소의 classic branch protection rule은 `main`에 적용 중이다. PR 필수, 승인 1개, Code Owner 승인, 새 커밋 push 시 기존 승인 해제, 대화 해결을 요구한다. “Do not allow bypassing the above settings”는 꺼 두어 관리자 `@jhc1000`만 이 요구를 우회할 수 있다. Force push와 브랜치 삭제는 “Rules applied to everyone including administrators”에서 계속 금지되어 관리자도 할 수 없다.

### GitHub 설정

1. `.github/CODEOWNERS`에 `* @jhc1000`을 지정한다. Code Owner 승인 요구는 CODEOWNERS 파일이 기본 브랜치에 들어간 뒤 켠다.
2. 공개 저장소의 `Settings → Branches → Add branch protection rule`에서 branch name pattern을 `main`으로 설정하고 다음을 켠다.
   - Require a pull request before merging
   - Required approvals: `1`
   - Require review from Code Owners
   - Dismiss stale pull request approvals when new commits are pushed
   - Require conversation resolution before merging
3. 팀장이 일반 PR 승인 규칙을 우회할 수 있게 하려면 “Do not allow bypassing the above settings”를 끈다. 관리자에게만 적용되는 우회이므로 팀원에게 Admin 권한을 주지 않는다. 일반 팀원은 Write 권한으로 초대한다.
4. “Rules applied to everyone including administrators”에서 Allow force pushes와 Allow deletions를 끄면 팀장도 force push하거나 `main`을 삭제할 수 없다.
5. PR author 본인의 승인은 승인으로 계산되지 않는다. 팀원이 만든 PR은 팀장이 Code Owner로 승인하고, 팀장 본인 변경은 관리자 우회로 반영할 수 있다.

### GitHub 웹사이트에서 PR 검토·승인·merge

**팀원이 작성한 PR 승인:** 팀장 `@jhc1000`은 **Pull requests**에서 PR을 열고 **Files changed**에서 diff를 검토한다. **Review changes**를 누르고 의견을 남긴 뒤 **Approve**를 선택하고 **Submit review**를 누른다. 수정이 필요하면 **Request changes**를 선택한다. 승인 후 대화가 모두 해결됐고 필수 검사가 통과했는지 확인한 다음 **Merge pull request**로 merge한다. GitHub의 화면별 절차는 [PR 리뷰 공식 안내](https://docs.github.com/en/pull-requests/how-tos/review-pull-requests/reviewing-proposed-changes-in-a-pull-request)를 참고한다.

**관리자가 본인 PR을 반영하는 경우:** 작성자는 자기 PR을 승인할 수 없다. 팀장 계정으로 로그인했더라도 본인 리뷰는 승인으로 계산되지 않는다. 이 저장소에서는 `main` 보호 규칙의 관리자 우회가 허용되어 있으므로 다음처럼 진행한다.

1. `main`을 대상으로 열린 PR에서 **Files changed**를 검토하고 변경 내용과 가능한 검사를 확인한다.
2. merge 영역에서 **Merge without waiting for requirements to be met (bypass rules)**를 선택한다.
3. 보호 규칙 우회 확인 내용을 읽고, 의도한 변경이 맞을 때만 merge 확인을 완료한다.

이 선택은 승인 요구와 같은 `main` 보호 규칙을 건너뛰어 merge한다. 승인 리뷰를 생성하지 않으며 팀원 권한에는 표시되거나 허용되지 않는다. 관리자도 일반 팀원 PR에서는 먼저 Code Owner 승인을 받는 절차를 따른다. 필요한 경우에만 예외적으로 사용한다. 최근 예시로 PR #2는 관리자 우회로 merge됐고, GitHub에서 merge commit `7e6f86f`를 확인했다. [GitHub 관리자 우회 설명](https://docs.github.com/en/repositories/configuring-branches-and-merges-in-your-repository/managing-protected-branches/about-protected-branches)을 참고한다.

공개 저장소에서는 GitHub Free에서도 classic branch protection을 사용할 수 있다. 보호 브랜치는 PR과 Code Owner 리뷰 요구를 강제할 수 있으며, 관리자에게는 기본적으로 우회 권한이 적용될 수 있다. 자세한 내용은 [GitHub 보호 브랜치](https://docs.github.com/en/repositories/configuring-branches-and-merges-in-your-repository/managing-protected-branches/about-protected-branches)와 [Code Owners](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/about-code-owners)를 참고한다.

`Settings → Collaborators`에서 팀원 계정을 초대하고 `Write` 권한을 부여한다. Admin은 팀장 `@jhc1000`에게만 유지해야 팀장 우회 예외가 다른 팀원에게 확대되지 않는다.

### 연습 예시: Issue → 브랜치 → PR

아래 흐름과 복사해 쓸 수 있는 메시지 본문은 [팀원 저장소 관리 가이드](team_member_guide.md)에 자세히 정리했다. 요약하면 Issue에 목표와 완료 조건을 기록하고 `chan-dev` 개인 브랜치에서 `feature/42-gait-trajectory`를 만들어 작업한 뒤, 작업 브랜치를 `chan-dev`로 보내는 PR을 연다. 준비된 변경은 `chan-dev`에서 `main`으로 최종 PR을 열고 팀장 `@jhc1000`의 Code Owner 승인을 받는다. Issue에는 `owner:chan-dev` 라벨과 Assignee를 지정한다. 팀장은 관리자 권한으로 승인 규칙을 우회할 수 있지만, 팀원은 우회할 수 없다.

## 7. ROS 2 CI와 검증 기준

첫 CI는 ROS 2 Jazzy/Ubuntu 기준으로 다음 순서를 자동 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

CI를 branch protection 필수 check로 지정하기 전에 clean runner에서 안정적으로 성공하는지 확인한다. 이후 Python lint, interface build, launch import/parse, URDF/Xacro 검사, headless Gazebo smoke test와 rosbag 회귀검증을 추가할 수 있다. 실물 CAN 검증은 CI와 별도 수동 검증 항목으로 기록한다.

ROS 2의 [colcon 튜토리얼](https://docs.ros.org/en/rolling/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)은 workspace 빌드 산출물 `build/`, `install/`, `log/`와 `colcon test`를 설명한다.

## 8. 릴리스와 변경 이력

- 첫 포트폴리오 기준선을 `v0.1.0` 같은 Git tag로 표시한다. 인터페이스가 실험 중이면 `0.x` 범위를 유지한다.
- GitHub Release에는 변경 요약, 테스트 환경, ROS distro, 알려진 제한, demo 링크를 기록한다.
- message/action/service 변경과 호환성 영향은 release note에 명시한다.
- 기능 완료와 검증 완료(빌드, 시뮬레이션, 실물)를 구분해 기록한다.

## 9. 팀원의 일상 작업 흐름

```bash
# 처음 한 번만 clone
git clone https://github.com/jhc1000/dummy_wheelleg.git
cd dummy_wheelleg

# GitHub 이름이 chan-dev인 팀원의 개인 브랜치 최초 생성
git switch main
git pull --ff-only origin main
git switch -c chan-dev
git push -u origin chan-dev

# Issue #42 작업 브랜치 생성
git switch chan-dev
git switch -c feature/42-gait-trajectory

# 변경 및 검증
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
colcon test
colcon test-result --verbose

# 관련 변경만 commit 후 push
git status --short
git add src/robot_control docs
git commit -m "feat(control): add gait trajectory generator"
git push -u origin feature/42-gait-trajectory
```

GitHub에서 `feature/42-gait-trajectory`를 `chan-dev`로 보내는 PR을 열어 개인 브랜치에 작업을 모은다. Issue 완료 후 `chan-dev`를 `main`으로 보내는 최종 PR을 열고 본문에 `Closes #42`를 적는다. 팀장은 Code Owner로 `main` 대상 PR을 검토하고 승인한다. 새 커밋은 이전 승인을 무효화하므로 다시 승인을 받아야 한다. 각 팀원은 독립 clone/worktree를 사용하고 동일한 작업 디렉터리를 동시에 수정하지 않는다. 자세한 절차는 [팀원 가이드](team_member_guide.md)를 따른다.

## 10. 저장소 운영 점검 체크리스트

- [ ] `git rev-parse --show-toplevel`이 독립 프로젝트 경로를 가리킨다.
- [ ] `git status`/staged diff에 상위 홈 파일, `.env`, token, SSH/AWS 설정이 없다.
- [ ] 빌드 산출물, Python 캐시, 개인 bag/database가 추적되지 않는다.
- [ ] 외부 mesh, 코드, 이미지/GIF 출처와 재배포 권한을 확인했다.
- [ ] 루트 `LICENSE`를 결정했고 package metadata와 README를 맞췄다.
- [ ] README의 setup/launch 명령이 현재 패키지와 일치한다.
- [ ] Jazzy clean build 및 최소 테스트 결과를 재현했다.
- [x] 공개 저장소 `dummy_wheelleg`의 기본 브랜치가 `main`이다.
- [x] 팀원 PR에 팀장 Code Owner 승인 필수이며, 관리자 우회는 팀장에게만 허용했다.
- [x] force push 및 `main` 삭제는 관리자 포함 모두 금지했다.
- [ ] 팀원은 필요한 경우 최소 Write 권한으로 초대한다. 팀장 계정은 CODEOWNERS에 등록되어 있다.
- [ ] 대용량 GIF/모델/bag 배포 방식을 정했다.

## 참고 자료

- [GitHub flow](https://docs.github.com/en/get-started/using-github/github-flow)
- [Pull request 및 리뷰](https://docs.github.com/en/pull-requests/get-started/about-pull-requests)
- [Protected branches](https://docs.github.com/en/repositories/configuring-branches-and-merges-in-your-repository/managing-protected-branches/about-protected-branches)
- [Code Owners](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/about-code-owners)
- [GitHub plans](https://docs.github.com/en/get-started/learning-about-github/githubs-plans)
- [PR 템플릿과 Code Owners](https://docs.github.com/en/pull-requests/reference/managing-and-standardizing-pull-requests)
- [GitHub 라이선스 안내](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/licensing-a-repository)
- [GitHub 대용량 파일](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)
- [GitHub secret scanning](https://docs.github.com/en/code-security/concepts/secret-security/about-alerts)
- [ROS 2 colcon 튜토리얼](https://docs.ros.org/en/rolling/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)
