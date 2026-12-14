#pragma once
#include <functional>
struct UpdaterStub { std::function<void(size_t, size_t)> cb; void onProgress(std::function<void(size_t, size_t)> f) { cb = f; } };
extern UpdaterStub Update;
