"use strict";

const views = [...document.querySelectorAll("[data-view]")];
const nav = [...document.querySelectorAll("nav a")];
const records = views.slice(1).flatMap(view => [...view.querySelectorAll("[data-record]")]);
const searchableText = new Map(records.map(record => [record, record.textContent.toLowerCase()]));
const search = document.querySelector("#search");
const milestone = document.querySelector("#milestone");
const qualification = document.querySelector("#qualification");
const result = document.querySelector("#result");

function clearFilters() {
  search.value = "";
  milestone.value = "";
  qualification.value = "";
}

const documentGroups = [...document.querySelectorAll(".document-group")];
const initialGroupState = new Map(documentGroups.map(group => [group, group.open]));
let wasFiltering = false;

function render() {
  const selected = views.find(view => "#" + view.id === location.hash) || views[0];
  const terms = search.value.toLowerCase().trim().split(/\s+/).filter(Boolean);
  const filtering = Boolean(terms.length || milestone.value || qualification.value);
  let count = 0;

  for (const record of records) {
    const matches =
      terms.every(term => searchableText.get(record).includes(term)) &&
      (!milestone.value || record.dataset.milestones.split(" ").includes(milestone.value)) &&
      (!qualification.value || record.dataset.status === qualification.value);
    record.hidden = filtering && !matches;
    if (filtering && matches) count++;
  }

  for (const group of documentGroups) {
    const visible = group.querySelectorAll("[data-record]:not([hidden])").length;
    group.hidden = filtering && !visible;
    if (filtering) group.open = true;
    else if (wasFiltering) group.open = initialGroupState.get(group);
    group.querySelector(".group-count").textContent = filtering
      ? `${visible} matching`
      : `${group.querySelectorAll("[data-record]").length} documents`;
  }
  wasFiltering = filtering;

  views.forEach((view, index) => {
    view.hidden = filtering
      ? index === 0 || !view.querySelector("[data-record]:not([hidden])")
      : view !== selected;
  });

  for (const link of nav) {
    if (!filtering && link.hash === "#" + selected.id) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  }

  result.hidden = !filtering;
  result.textContent = count
    ? `${count} matching ${count === 1 ? "record" : "records"} across the dashboard`
    : "No records match these filters.";
}

search.addEventListener("input", render);
milestone.addEventListener("change", render);
qualification.addEventListener("change", render);
document.querySelector("#clear").addEventListener("click", () => {
  clearFilters();
  render();
  search.focus();
});
nav.forEach(link => link.addEventListener("click", () => {
  clearFilters();
  render();
}));
document.querySelector(".skip").addEventListener("click", event => {
  event.preventDefault();
  document.querySelector("#main").focus();
});
window.addEventListener("hashchange", render);
document.querySelector(".filters").hidden = false;
render();
