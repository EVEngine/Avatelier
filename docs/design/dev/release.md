# Release workflow

The standalone CLI follows EVEngine’s pre-release and validation model. A plain tag push does not publish anything. Avatelier has one main branch and packages the CPU tools directly from the tag. No engine SDK, version branch or merge PR is generated.

## Preview

Run **Actions → Release → Run workflow** on main with the tag blank to test the selected commit (archive version `0.0.0`), or enter an existing tag. Leave `publish` unchecked. The three builds upload only Actions artifacts. The preview uses packaging logic from the workflow branch and builds the exact commit behind the supplied tag.

## Publish

1. Merge the release commit into the default branch. Create a GitHub release targeting that commit with a new tag such as `v0.1.1`. Write the release notes and mark it as a pre-release before publishing.
2. Windows x64, Linux x64 and macOS arm64 run Debug and Release tests. Each runner extracts its own archive and verifies GLB, muscle OBJ and measurement fitting.
3. After all jobs pass, the finish job uploads the three archives and SHA256SUMS.txt, downloads them again, checks their hashes and promotes the pre-release. Only this job has write access.

If validation fails, inspect the logs. To retry the same candidate, dispatch Release on main with the same tag and `publish` checked. This replaces matching assets on that pre-release. A partial upload can leave files on the candidate. A stable release is rejected. For source changes, use a new tag.

## 中文

在 Actions 的 Release 页面选择 main ，标签留空验证当前提交，或输入已有标签验证该版本，默认仅预演。正式发布时，从默认分支已合入的提交创建并发布 GitHub 预发布版，标签使用 v主版本.次版本.修订号。三个平台的测试、解压运行和回下载校验全部通过后自动转为正式版。仅推送标签不会发布。

重试同一预发布版时勾选 publish，会替换该预发布版的同名文件。正式版不能重发。源码有变更时请使用新标签。
