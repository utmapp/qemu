============================
QEMU mainline + fixes of UTM
============================

This branch is upstream QEMU with fixes that were found while working on
`UTM's fork of QEMU <https://github.com/utmapp/qemu>`_. It is not the
QEMU that UTM uses, and it is not an official branch of the QEMU project.

What is in here
===============

The commits after this one fix issues that also exist upstream.
Features and fixes that only matter to UTM stay in the fork.

* **Only tested changes go here.** The issue was verified on mainline,
  and so was the fix.
* **The branch stays close to upstream.** It is a series of commits on
  top of mainline and gets rebased, so do not base your work on it.
* **The commits are easy to pick.** Changes that belong together are next
  to each other and do not depend on the rest of the series.

Why this is not upstream
========================

The code and the commit messages were written by LLMs. QEMU limits how
much of a contribution can be, and wants commit messages to be written by
humans. See `docs/devel/llm-usage.rst <docs/devel/llm-usage.rst>`_ for the
policy. That is why these changes are not submitted.

Please do not send the commits to the QEMU mailing list as they are.

How you can help
================

If you find any of these changes useful, **please rewrite them without
AI**, so that they are eligible to be upstreamed. The commit messages
explain the issue and how it shows, which should be a good start.

Then follow `docs/devel/submitting-a-patch.rst
<docs/devel/submitting-a-patch.rst>`_.

License
=======

The same as QEMU, see `LICENSE <LICENSE>`_. The original README is in the
parent of the commit that added this one.
