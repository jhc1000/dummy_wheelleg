# 팀원 저장소 관리 가이드

이 문서는 GitHub 저장소 [`jhc1000/dummy_wheelleg`](https://github.com/jhc1000/dummy_wheelleg)에서 Issue를 작업 브랜치, Pull Request로 이어서 제출하는 방법을 안내한다. 이 저장소의 기본 브랜치는 `main`이며 ROS 2 Jazzy를 기준으로 한다.

## 1. 권한과 작업 원칙

- 저장소는 공개라 누구나 코드를 읽고 clone할 수 있다. 브랜치를 push하고 PR을 만들려면 팀장이 `Settings → Collaborators`에서 팀원을 `Write` 권한으로 초대해야 한다.
- 일반 팀원은 `Write`만 사용한다. `Admin` 권한은 저장소 관리자인 팀장 `@jhc1000`에게만 둔다.
- `main`에 직접 push하지 않는다. 변경은 Issue별 브랜치에서 작업해 PR로 제출한다.
- 각 팀원은 GitHub 사용자 이름과 같은 개인 통합 브랜치(예: `chan-dev`)를 만들고, 작업 결과를 먼저 그 브랜치에 모은다. `main`은 공개 기준 코드로 유지하며 팀원 작업 브랜치의 PR 대상으로 직접 사용하지 않는다.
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

Issue의 **Assignees**에 작업자를 지정하고 `control`, `feature` 같은 작업 영역/종류 라벨을 붙인다. 추가로 팀원별 `owner:<github-username>` 라벨을 만들어 작업자 표시용으로 붙인다. 예를 들어 GitHub 이름이 `chan-dev`라면 `owner:chan-dev`를 사용한다. GitHub 이름은 개인 식별용 라벨이며, 실제 담당자 지정은 Assignees도 함께 설정한다. 팀장이나 Issue 작성자는 필요하면 **Labels → Edit labels**에서 새 라벨을 만들 수 있다.

## 4. 개인 브랜치와 Issue 작업 브랜치 만들기

처음 작업할 때 본인의 GitHub 사용자 이름으로 개인 통합 브랜치를 한 번 만든다. 개인 브랜치는 여러 Issue 작업을 모으는 브랜치다. 이후 각 Issue는 개인 브랜치에서 별도의 작업 브랜치를 만들어 진행한다.

```bash
git switch main
git pull --ff-only origin main
git switch -c chan-dev
git push -u origin chan-dev

# Issue #42 작업 시작
git switch chan-dev
git pull --ff-only origin chan-dev
git switch -c feature/42-gait-trajectory
```

개인 브랜치 이름은 GitHub 사용자 이름 그대로 사용한다. Issue 브랜치는 `feature/42-gait-trajectory`, `fix/57-motor-timeout`, `docs/61-quickstart`처럼 `종류/Issue번호-짧은-설명`으로 짓는다. 각 Issue 작업 브랜치는 개인 브랜치에서 만들며, 한 브랜치에는 하나의 Issue만 담는다.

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

`git add` 뒤 `git status --short`로 `.env`, 빌드 산출물, 무관한 파일이 포함되지 않았는지 확인한다. 이후 같은 Issue 브랜치에서 변경을 이어갈 때는 `git push`를 사용한다.

## 7. Pull Request 열기

GitHub에서 **Pull requests → New pull request**를 선택하고 다음처럼 설정한다.

- **base:** `chan-dev`
- **compare:** `feature/42-gait-trajectory`
- **제목:** `feat(control): add gait trajectory generator`
- **팀장 리뷰 요청:** `@jhc1000`

개인 브랜치 대상 중간 PR 본문 예시:

```markdown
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

이 PR은 Issue 작업 브랜치를 본인의 개인 브랜치에 합치는 중간 단계다. 이 단계에서는 Issue를 자동 종료하는 `Closes #42`를 쓰지 않는다. 개인 브랜치의 변경을 `main`으로 올리는 최종 PR에서 `Closes #42`를 사용한다. PR은 다른 사람이 변경 목적, 영향 패키지, 검증 결과를 파악할 수 있도록 작성한다.

## 8. 리뷰 반영과 merge

1. 팀장이 Code Owner로 코드를 검토한다. 팀원 승인은 팀장 승인을 대신하지 못한다.
2. `Request changes`를 받으면 같은 브랜치에서 수정하고 새 commit을 push한다.
3. 새 commit이 올라오면 기존 승인이 해제되므로 팀장에게 다시 리뷰를 요청한다.
4. 리뷰 대화를 해결하고 개인 브랜치 대상 PR을 merge한다. Issue가 끝날 때까지 이 과정을 반복할 수 있다.
5. Issue 작업이 완료되고 개인 브랜치를 `main`에 반영할 준비가 되면, 개인 브랜치를 `main`으로 보내는 별도의 최종 PR을 연다. 변경된 모든 Issue를 본문에 적고 적절한 경우 각 Issue의 `Closes #번호`를 포함한다. 이 PR에는 팀장 `@jhc1000`의 Code Owner 승인이 필요하다.
6. 팀원은 보호된 `main`에 직접 push하거나 관리자 예외를 사용할 수 없다.

팀장이 작성한 PR은 작성자 본인의 승인이 승인으로 인정되지 않는다. 이 저장소에서는 팀장이 관리자 권한으로 승인 규칙을 우회할 수 있다. Force push와 `main` 삭제는 팀장에게도 허용되지 않는다.

## 9. 최신 `main` 반영과 작업 마무리

작업 중 `main`에 변경이 추가되면 먼저 개인 브랜치에 최신 `main`을 반영하고, 그 뒤 작업 브랜치에도 개인 브랜치 변경을 반영한다.

```bash
git fetch origin
git switch chan-dev
git merge origin/main
git push

git switch feature/42-gait-trajectory
git merge chan-dev
```

충돌이 나면 같은 파일의 충돌 표시를 정리하고 검증한 다음 merge commit을 만든다. PR merge 후에는 `main`으로 돌아와 최신 내용을 받아 다음 Issue를 준비한다.

```bash
git switch chan-dev
git pull --ff-only origin chan-dev

# 최종 PR이 main에 merge된 뒤
git switch main
git pull --ff-only origin main
```

실행 명령, 패키지별 launch와 알려진 제한은 [실행 가이드](exec.md), 팀의 저장소 정책과 관리자용 원격 브랜치 정리 절차는 [저장소 관리 가이드](repository_management.md)를 참고한다.
