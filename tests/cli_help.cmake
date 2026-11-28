execute_process(COMMAND "${RENDERER}" --help
    RESULT_VARIABLE status OUTPUT_VARIABLE help ERROR_VARIABLE error ENCODING UTF-8)
if(NOT status STREQUAL "0" OR NOT error STREQUAL "")
    message(FATAL_ERROR "帮助命令退出码为 ${status}，错误输出为 ${error}")
endif()

foreach(fragment IN ITEMS "场景选择" "每像素采样数" "基准测试参数" "--render" "--benchmark" "--output")
    string(FIND "${help}" "${fragment}" position)
    if(position EQUAL -1)
        message(FATAL_ERROR "命令行帮助缺少「${fragment}」")
    endif()
endforeach()
