"""前视装甲板定距悬停候选入口。"""
from boom_birds_bringup.tag_task_launch import taskLaunch


def generate_launch_description():
    return taskLaunch("front_standoff_hold")
