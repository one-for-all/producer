const { rspack } = require("@rspack/core");
const WasmPackPlugin = require("@wasm-tool/wasm-pack-plugin");
const path = require("path");

const isDev = process.env.NODE_ENV === "development";
// Same convention as ../simulator: the production bundle lands in ../docs,
// which is tracked for Pages-style hosting.
const dist = path.resolve(__dirname, "../docs");

module.exports = {
  mode: isDev ? "development" : "production",
  entry: "./src/index.ts",
  devtool: isDev ? "inline-source-map" : "source-map",
  output: {
    path: dist,
    filename: "bundle.js",
    clean: true,
  },
  resolve: {
    extensions: [".ts", ".js"],
  },
  experiments: {
    asyncWebAssembly: true,
  },
  performance: { hints: false },
  module: {
    rules: [
      {
        test: /\.ts$/,
        exclude: /node_modules/,
        loader: "builtin:swc-loader",
        options: {
          // Pin the output target; swc's default would otherwise downlevel
          // further than tsconfig.json's target and diverge from what tsc checks.
          jsc: { parser: { syntax: "typescript" }, target: "es2022" },
        },
      },
    ],
  },
  plugins: [
    new rspack.CopyRspackPlugin({
      patterns: [
        { from: "static", noErrorOnMissing: true, globOptions: { ignore: ["**/index.html"] } },
        // The assembly behind the "try the demo" link is the test fixture itself.
        { from: "../tests/fixtures/demo.step" },
      ],
    }),

    new rspack.HtmlRspackPlugin({
      template: "./static/index.html",
    }),

    new WasmPackPlugin({
      crateDirectory: path.resolve(__dirname, "../"),
    }),
  ],
  devServer: { static: dist },
};
