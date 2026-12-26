export function install(py, files) {
  const home = "/home/pyodide/";
  for (const folder of ["cup", "physics", "studio"])
    py.FS.mkdirTree(home + folder);
  for (const [name, bytes] of Object.entries(files))
    py.FS.writeFile(home + name, bytes);
  py.runPython("from studio.console import invoke");
  return py.globals.get("invoke");
}
