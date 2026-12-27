// raylib 5.5 calls this; Emscripten's GLFW port only gained it in 3.1.56. The
// page handles device pixel ratio itself, so an empty version is enough.
if (!('glfwSetWindowContentScaleCallback' in LibraryManager.library)) {
  mergeInto(LibraryManager.library, {
    glfwSetWindowContentScaleCallback: function (window, callback) { return 0; },
  });
}
