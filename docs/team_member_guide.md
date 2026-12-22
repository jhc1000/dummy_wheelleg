# 팀원 저장소 관리 가이드

이 문서는 GitHub 저장소 [`jhc1000/dummy_wheelleg`](https://github.com/jhc1000/dummy_wheelleg)에서 Issue를 작업 브랜치, Pull Request로 이어서 제출하는 방법을 안내한다. 이 저장소의 기본 브랜치는 `main`이며 ROS 2 Jazzy를 기준으로 한다.

## 1. 권한과 작업 원칙

- 저장소는 공개라 누구나 코드를 읽고 clone할 수 있다. 브랜치를 push하고 PR을 만들려면 팀장이 `Settings → Collaborators`에서 팀원을 `Write` 권한으로 초대해야 한다.
- 일반 팀원은 `Write`만 사용한다. `Admin` 권한은 저장소 관리자인 팀장 `@jhc1000`에게만 둔다.
- `main`에 직접 push하지 않는다. 변경은 Issue별 브랜치에서 작업해 PR로 제출한다.
- 팀원의 PR에는 팀장 `@jhc1000`의 Code Owner 승인이 필요하다. 승인 없이 merge할 수 없다.
- 팀장은 관리자 권한으로 승인 규칙을 우회할 수 있다. 이 예외는 팀원에게 적용되지 않는다. Force push와 `main` 삭제는 관리자도 할 수 없다.
- `.env`, 토큰, 비밀번호, 개인 SSH/AWS 자격증명, 개인 rosbag은 커밋하지 않는다.

## 2. 저장소 clone과 ROS 환경 준비

처음 한 번 clone한다.

```bash
git clone https://github.com/jhc1000/dummy_wheelleg.git
cd dummy_wheelleg
```

각 새 터미널에서 ROS 2 환경을 불러온다. 상세 패키지 설치 및 실행 방법은 [실행 가이드](exec.md)를 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
```

## 3. Issue 만들기

작업을 시작하기 전에 GitHub의 **Issues → New issue**에서 목표와 완료 조건을 합의한다. Issue 제목에는 작업 영역과 목적을 적고 본문에는 영향 범위와 검증 방법을 기록한다.

**예시: Issue #42**

```text
제목: [control] 보행 궤적 생성기 추가

## 목표
wheelleg_control_node에서 단계별 보행 궤적을 생성한다.

## 변경 범위
- robot_control의 궤적 생성 로직과 설정
- 기존 action/message 인터페이스는 유지

## 완료 조건
- 유효한 명령에 대해 기대한 궤적을 생성한다.
- ROS 2 Jazzy에서 colcon build가 성공한다.
- 테스트 또는 시뮬레이션 결과와 제한사항을 PR에 기록한다.

## 제외 범위
- CAN 프로토콜 변경
- 실물 로봇 안전성 검증
```

Issue에 담당자를 지정하고 `control`, `feature` 같은 라벨을 붙인다. Issue 번호를 브랜치와 PR에 사용하면 작업 추적이 쉬워진다.

## 4. Issue 브랜치 만들기

`main`의 최신 변경을 가져온 뒤 Issue 번호를 포함한 작업 브랜치를 만든다.

```bash
git switch main
git pull --ff-only origin main
git switch -c feature/42-gait-trajectory
```

브랜치 이름은 `feature/42-gait-trajectory`, `fix/57-motor-timeout`, `docs/61-quickstart`처럼 `종류/Issue번호-짧은-설명`으로 짓는다. 브랜치 하나는 하나의 Issue와 목적을 다룬다.

## 5. 변경하고 검증하기

ROS 2 작업 공간에서 필요한 패키지를 설치하고 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

하드웨어나 GUI가 필요해 실행하지 못한 검증은 성공한 것처럼 쓰지 말고, PR 본문에 실행하지 못한 이유를 적는다. 기존 토픽, 메시지, action/service 인터페이스를 바꾸면 관련 publisher, subscriber, client/server 및 문서도 함께 확인한다.

## 6. 변경을 commit하고 push하기

작업 내용과 파일 범위를 확인한 뒤 관련 파일만 commit한다.

```bash
git status --short
git add src/robot_control docs
git commit -m "feat(control): add gait trajectory generator"
git push -u origin feature/42-gait-trajectory
```

`git add` 뒤 `git status --short`로 `.env`, 빌드 산출물, 무관한 파일이 포함되지 않았는지 확인한다. 이후 같은 브랜치에서 변경을 이어갈 때는 `git push`를 사용한다.

## 7. Pull Request 열기

GitHub에서 **Pull requests → New pull request**를 선택하고 다음처럼 설정한다.

- **base:** `main`
- **compare:** `feature/42-gait-trajectory`
- **제목:** `feat(control): add gait trajectory generator`
- **팀장 리뷰 요청:** `@jhc1000`

PR 본문 예시:

```markdown
Closes #42

## 변경 내용
- 단계별 보행 궤적 생성 로직을 추가했습니다.
- robot_control 설정을 갱신했습니다.

## 검증
- [x] colcon build --symlink-install
- [x] colcon test
- [ ] Gazebo에서 보행 궤적 확인 (미실행: 현재 환경에 Gazebo 없음)

## 영향 및 참고
- 인터페이스 변경: 없음
- 알려진 제한: 실물 CAN 하드웨어 검증은 하지 않음
```

PR은 다른 사람이 변경 목적, 영향 패키지, 검증 결과를 파악할 수 있도록 작성한다. 관련 Issue를 `Closes #42`로 연결하면 PR merge 후 Issue가 자동으로 닫힌다.

## 8. 리뷰 반영과 merge

1. 팀장이 Code Owner로 코드를 검토한다. 팀원 승인은 팀장 승인을 대신하지 못한다.
2. `Request changes`를 받으면 같은 브랜치에서 수정하고 새 commit을 push한다.
3. 새 commit이 올라오면 기존 승인이 해제되므로 팀장에게 다시 리뷰를 요청한다.
4. 리뷰 대화를 해결하고 팀장 승인을 받은 뒤, GitHub에서 merge한다.
5. 팀원은 보호된 `main`에 직접 push하거나 관리자 예외를 사용할 수 없다.

팀장이 작성한 PR은 작성자 본인의 승인이 승인으로 인정되지 않는다. 이 저장소에서는 팀장이 관리자 권한으로 승인 규칙을 우회할 수 있다. Force push와 `main` 삭제는 팀장에게도 허용되지 않는다.

## 9. 최신 `main` 반영과 작업 마무리

작업 중 `main`에 변경이 추가되면 작업 브랜치에서 최신 변경을 합친다.

```bash
git fetch origin
git switch feature/42-gait-trajectory
git merge origin/main
```

충돌이 나면 같은 파일의 충돌 표시를 정리하고 검증한 다음 merge commit을 만든다. PR merge 후에는 `main`으로 돌아와 최신 내용을 받고 작업 브랜치를 삭제한다.

```bash
git switch main
git pull --ff-only origin main
git branch -d feature/42-gait-trajectory
git push origin --delete feature/42-gait-trajectory
```

실행 명령, 패키지별 launch와 알려진 제한은 [실행 가이드](exec.md), 팀의 저장소 정책과 branch protection은 [저장소 관리 가이드](repository_management.md)를 참고한다.


## 10. `docs/update-management-guide` 브랜치 삭제 예시

`docs/update-management-guide`의 변경은 현재 `main`에 merge되어 있으므로 이 브랜치는 삭제해도 된다. 삭제 전에 현재 브랜치가 `main`인지 확인하고, `git branch --merged main` 결과에 삭제할 브랜치가 포함되는지 확인한다. 일반 clone에서는 다음 명령을 실행한다.

```bash
git switch main
git pull --ff-only origin main
git branch --merged main
git branch -d docs/update-management-guide
git push origin --delete docs/update-management-guide
git fetch --prune
```

`git branch -d`는 아직 merge되지 않은 로컬 브랜치 삭제를 막아준다. 목록에 브랜치가 없거나 `-d`가 거부하면 `-D`로 강제 삭제하지 말고 merge 여부와 현재 브랜치를 다시 확인한다. 로컬 브랜치 삭제와 GitHub 원격 브랜치 삭제는 별도 작업이다.

이 실행 환경의 `/home/chan/dummy_wheelleg_ws`는 Git 메타데이터를 `.git-data/`에 따로 보관한다. 여기서 직접 삭제 명령을 실행할 때는 먼저 아래 변수를 지정해야 한다. 일반적인 팀원 clone에서는 필요 없다.

```bash
export GIT_DIR="$PWD/.git-data"
export GIT_WORK_TREE="$PWD"
```
