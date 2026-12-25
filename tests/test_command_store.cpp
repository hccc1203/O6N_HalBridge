#include "o6n/command_store.hpp"

#include <cstdlib>

using namespace o6n;

static void check(bool condition) {
    if (!condition) std::abort();
}

int main() {
    CommandStore store;
    check(!store.get("a").has_value());

    store.put("a", {1, 2});
    auto first = store.get("a");
    check(first && first->data == Bytes{1, 2});

    // 覆盖语义：新命令顶掉还没取走的旧命令。
    store.put("a", {3});
    check(store.get("a")->data == Bytes{3});

    store.put("b", {4});
    auto batch = store.take();
    check(batch.size() == 2 && batch.count("a") && batch.count("b"));
    check(!store.get("a") && !store.get("b"));

    store.put("c", {5});
    store.clear();
    check(!store.get("c"));
    return 0;
}
