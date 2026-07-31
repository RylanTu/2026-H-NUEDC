该目录仅保存原“7路灰度+直角状态机”文件，方便必要时人工对照。

当前Keil工程不再引用本目录中的任何文件。
2026 H题第二题的循迹代码已经完全替换为：

1. libraries/user_driver/huidu12.c/.h
2. project/code/line_follow.c/.h
3. project/code/h2026_task2.c/.h

不要把本目录文件重新添加进Keil工程，否则会出现重复符号或重新启用旧逻辑。
