#!/bin/bash

#sudo apt install expect


# echo update_lib.sh 首次运行，务必修改下方dir路径，匹配机器人中个人项目文件夹！然后注释本两行以继续执行！
# exit

#务必修改dir！否则会覆盖别人的运行环境！
dir="~/zdd_lite_test"

sshCopy(){
    expect <(cat <<EOF
    set timeout 1
    spawn scp ../build/control_task_lite_all cat@192.168.1.12:$dir
    expect "password:" {
        send "1\n"
        interact
        puts "已更新控制文件到odroid main control board"
    }
    # spawn scp -r ../build/lib_files cat@192.168.1.12:$dir
    # expect "password:" {
    #     send "1\n"
    #     interact
    #     puts "已更新共享库文件lite_arm64,libonnxruntime到odroid main control board"
    # }
    # spawn scp ../build/libutil.a cat@192.168.1.12:$dir
    # expect "password:" {
    #     send "1\n"
    #     interact
    #     puts "已更新共享库文件util到odroid main control board"
    # }
    # spawn scp ../model/lite_dwaq.onnx cat@192.168.1.12:$dir/Model
    spawn scp ../model_v1.2/lite12_yuhan.onnx cat@192.168.1.12:$dir/Model
    expect "password:" {
        send "1\n"
        interact
        puts "已更新神经网络模型到odroid main control board"
    }
    # spawn scp ../Param/param_gait.yaml cat@192.168.1.12:$dir/Param
    # expect "password:" {
    #     send "1\n"
    #     interact
    #     puts "已更新配置文件param_gait.yaml到odroid main control board"
    # }
EOF
)
}

cat <(sshCopy 246)
sleep 1


