"""项目命令行帮助的中文显示；参数名称保留原样。"""
import argparse


class ChineseArgumentParser(argparse.ArgumentParser):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._positionals.title = '位置参数'
        self._optionals.title = '可选参数'
        for action in self._actions:
            if isinstance(action, argparse._HelpAction):
                action.help = '显示帮助并退出'

    def format_help(self):
        return super().format_help().replace('usage: ', '用法：')

    def format_usage(self):
        return super().format_usage().replace('usage: ', '用法：')

    def error(self, message):
        self.print_usage()
        self.exit(2, f'{self.prog}：参数错误：{message}\n')
