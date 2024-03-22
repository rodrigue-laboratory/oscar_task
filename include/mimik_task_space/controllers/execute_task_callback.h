#ifndef EXECUTE_TASK_CALLBACK_H_
#define EXECUTE_TASK_CALLBACK_H_

#include <functional>

#include <mimik_task_space/controllers/controller_manager.h>

namespace controllers {

using ExecuteTaskCallback = std::function<bool(ControllerManager&)>;

}

#endif  // EXECUTE_TASK_CALLBACK_H_
