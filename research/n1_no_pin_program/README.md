# N1 · No pin, program-installed pad / 无销程序装垫

3.3.3-no-pin-program-home · Simulation research source snapshot. No formal Home result. An earlier development trajectory met 25/25 applicable fixed-open checks. Its submission was rejected. Those checks do not establish completion of the original task.

本目录为独立研究快照。旧开发轨迹按固定常开门口径满足 25/25 个适用项，旧提交仍被拒绝。该结果不能替代新一轮 Home 验收，也不能作为原题通过的依据。

## Review path / 审阅入口

- home_program.py starts one new session. program_brain.py checks observed actions and the service event. provenance.py links the evidence to a run, source and clock. final_vision.py uses current head RGB-D. Two distinct, successful views at least 300 simulated milliseconds apart are required for submission.
- audit_program.py checks the sealed episode separately. Acceptance of a request does not guarantee physical success. Historical branch tools are for development only.
- 正式入口要求全新回合。程序装垫事件须绑定本轮。末端复观要求至少间隔 300 仿真毫秒的不同头部画面。封存后独立判分。历史分段及恢复工具不能用于正式轮。

## Integrity / 校验

Run `shasum -a 256 -c PUBLIC.sha256` in this directory. SHA256SUMS is the unchanged upstream manifest, digest `ec9adfa060f077376139f0a0610719649ded3bd027b20c06c57857c7b3099a67`. It intentionally cannot validate this partial distribution. The 89 unchanged local entries keep their original relative names. In home_program.py, audit_program.py and bootstrap.sh only the site-specific storage root is replaced with the illustrative path `/mnt/manufactory`. The original dedicated-directory checks remain.

Seven external entries and the original README.md, SKILL_USE.md, SOURCES.sha256, sources.sh, check.sh and freeze.sh are excluded. The locally linked elbow.py, surface.py, tactile.py and wrap.py are regular files here. No original scene, logs, receipt, trajectory, weights or private runtime are supplied. Some imports require the original research environment. Live policy calls can transmit observations to a configured model. Use authorized data only.

公开包用于代码审阅，不能直接启动原工位。请勿重建清单绕过校验。原冻结环境与公开副本分别核验。
